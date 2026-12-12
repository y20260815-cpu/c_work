using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading.Tasks;
using System.Windows.Forms;

internal sealed class HmiOtaUpdater : Form
{
    private const int DiscoveryPort = 42176;
    private const string DiscoveryProbe = "TRACKED_HMI_OTA_DISCOVER_V1";
    private const string DiscoveryReply = "TRACKED_HMI_OTA_V1|";

    private sealed class Device
    {
        public IPAddress Address;
        public string Version;

        public override string ToString()
        {
            return string.Format("HMI  {0}  ·  FW {1}", Address, Version);
        }
    }

    private readonly ListBox devices = new ListBox();
    private readonly TextBox file = new TextBox();
    private readonly Button scan = new Button { Text = "HMI 검색" };
    private readonly Button browse = new Button { Text = "파일 선택" };
    private readonly Button upload = new Button { Text = "펌웨어 업데이트" };
    private readonly ProgressBar progress = new ProgressBar();
    private readonly Label status = new Label();
    private bool busy;

    [STAThread]
    private static void Main()
    {
        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        Application.Run(new HmiOtaUpdater());
    }

    private HmiOtaUpdater()
    {
        Text = "Tracked Follower HMI OTA";
        ClientSize = new Size(560, 350);
        FormBorderStyle = FormBorderStyle.FixedDialog;
        MaximizeBox = false;
        StartPosition = FormStartPosition.CenterScreen;
        Font = SystemFonts.MessageBoxFont;

        Controls.Add(new Label { Text = "같은 네트워크의 HMI", Location = new Point(16, 20), AutoSize = true });
        scan.SetBounds(435, 12, 109, 30);
        devices.SetBounds(16, 49, 528, 122);
        file.SetBounds(16, 185, 410, 25);
        file.ReadOnly = true;
        browse.SetBounds(435, 181, 109, 30);
        upload.SetBounds(16, 225, 528, 36);
        progress.SetBounds(16, 273, 528, 17);
        status.SetBounds(16, 301, 528, 43);
        Controls.AddRange(new Control[] { scan, devices, file, browse, upload, progress, status });

        devices.SelectedIndexChanged += delegate { UpdateControls(); };
        scan.Click += async delegate { await ScanAsync(); };
        browse.Click += delegate
        {
            using (var dialog = new OpenFileDialog())
            {
                dialog.Filter = "P4 펌웨어 (*.bin)|*.bin";
                dialog.CheckFileExists = true;
                if (dialog.ShowDialog(this) == DialogResult.OK) file.Text = dialog.FileName;
            }
            UpdateControls();
        };
        upload.Click += async delegate { await UploadAsync(); };
        Shown += async delegate { await ScanAsync(); };
        FormClosing += delegate(object sender, FormClosingEventArgs args) { args.Cancel = busy; };
        UpdateControls();
    }

    private void UpdateControls()
    {
        scan.Enabled = browse.Enabled = devices.Enabled = !busy;
        upload.Enabled = !busy && devices.SelectedItem != null && File.Exists(file.Text);
    }

    private async Task ScanAsync()
    {
        busy = true;
        UpdateControls();
        status.Text = "HMI 검색 중...";
        devices.Items.Clear();
        try
        {
            foreach (Device device in await Task.Run(() => Discover())) devices.Items.Add(device);
            if (devices.Items.Count > 0) devices.SelectedIndex = 0;
            status.Text = devices.Items.Count > 0
                ? "장치와 P4 앱 바이너리를 선택하세요."
                : "HMI를 찾지 못했습니다. PC와 HMI의 네트워크를 확인하세요.";
        }
        catch (Exception error) { status.Text = error.Message; }
        finally { busy = false; UpdateControls(); }
    }

    private static IEnumerable<Device> Discover()
    {
        var found = new SortedDictionary<string, Device>();
        byte[] query = Encoding.ASCII.GetBytes(DiscoveryProbe);
        using (var socket = new UdpClient(0))
        {
            socket.EnableBroadcast = true;
            socket.Client.ReceiveTimeout = 250;
            var broadcast = new IPEndPoint(IPAddress.Broadcast, DiscoveryPort);
            for (int attempt = 0; attempt < 3; ++attempt)
            {
                socket.Send(query, query.Length, broadcast);
                var timer = Stopwatch.StartNew();
                while (timer.ElapsedMilliseconds < 500)
                {
                    var peer = new IPEndPoint(IPAddress.Any, 0);
                    string reply;
                    try { reply = Encoding.ASCII.GetString(socket.Receive(ref peer)); }
                    catch (SocketException error)
                    {
                        if (error.SocketErrorCode != SocketError.TimedOut) throw;
                        break;
                    }
                    if (peer.Port != DiscoveryPort || !reply.StartsWith(DiscoveryReply, StringComparison.Ordinal))
                        continue;
                    string version = reply.Substring(DiscoveryReply.Length).Trim();
                    if (version.Length == 0 || version.Length > 31) continue;
                    found[peer.Address.ToString()] = new Device { Address = peer.Address, Version = version };
                }
            }
        }
        return found.Values;
    }

    private async Task UploadAsync()
    {
        var target = (Device)devices.SelectedItem;
        string path = file.Text;
        busy = true;
        progress.Value = 0;
        status.Text = "HMI에 업데이트 요청 중...";
        UpdateControls();
        var reporter = new Progress<int>(value =>
        {
            progress.Value = value;
            status.Text = value == 100 ? "HMI에서 펌웨어 검증 중..." : "펌웨어 전송 중...";
        });
        try
        {
            await Task.Run(() => Upload(target.Address, path, reporter));
            progress.Value = 100;
            status.Text = "업데이트 완료. HMI가 재부팅합니다.";
        }
        catch (Exception error) { status.Text = error.Message; }
        finally { busy = false; UpdateControls(); }
    }

    private static void Upload(IPAddress address, string path, IProgress<int> progress)
    {
        var request = (HttpWebRequest)WebRequest.Create("http://" + address + "/update");
        request.Method = "POST";
        request.ContentType = "application/octet-stream";
        request.Proxy = null;
        request.AllowAutoRedirect = false;
        request.AllowWriteStreamBuffering = false;
        request.KeepAlive = false;
        request.Timeout = 330000;
        request.ReadWriteTimeout = 330000;
        try
        {
            using (var firmware = File.OpenRead(path))
            {
                if (firmware.Length == 0 || firmware.ReadByte() != 0xe9)
                    throw new InvalidDataException("ESP 앱 바이너리를 선택하세요.");
                firmware.Position = 0;
                request.ContentLength = firmware.Length;
                using (Stream destination = request.GetRequestStream())
                {
                    byte[] buffer = new byte[16384];
                    int previous = -1;
                    int count;
                    while ((count = firmware.Read(buffer, 0, buffer.Length)) > 0)
                    {
                        destination.Write(buffer, 0, count);
                        int percent = (int)(firmware.Position * 100 / firmware.Length);
                        if (percent != previous) progress.Report(previous = percent);
                    }
                }
            }
            using (var response = (HttpWebResponse)request.GetResponse())
                if (response.StatusCode != HttpStatusCode.OK)
                    throw new IOException("업데이트 실패: HTTP " + (int)response.StatusCode);
        }
        catch (WebException error)
        {
            if (error.Response != null)
                using (var reader = new StreamReader(error.Response.GetResponseStream()))
                    throw new IOException(reader.ReadToEnd(), error);
            throw;
        }
        finally { request.Abort(); }
    }
}
