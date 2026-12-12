using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.RegularExpressions;
using System.Threading.Tasks;
using System.Windows.Forms;
using System.Xml.Linq;

internal sealed class StlinkTool : Form
{
    private readonly TextBox project = new TextBox();
    private readonly TextBox binary = new TextBox();
    private readonly TextBox address = new TextBox();
    private readonly TextBox ide = new TextBox();
    private readonly TextBox programmer = new TextBox();
    private readonly TextBox log = new TextBox();
    private readonly Button build = new Button();
    private readonly Button flash = new Button();
    private readonly Button buildFlash = new Button();
    private readonly List<Control> inputs = new List<Control>();
    private bool busy;

    [STAThread]
    private static void Main()
    {
        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        Application.Run(new StlinkTool());
    }

    private StlinkTool()
    {
        Text = "STM32 빌드 / ST-LINK 플래시";
        Icon = Icon.ExtractAssociatedIcon(Application.ExecutablePath);
        MinimumSize = new Size(740, 520);
        Size = new Size(900, 650);
        StartPosition = FormStartPosition.CenterScreen;
        Font = new Font("맑은 고딕", 9F);

        var layout = new TableLayoutPanel {
            Dock = DockStyle.Fill, Padding = new Padding(12), ColumnCount = 3, RowCount = 8
        };
        layout.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 135));
        layout.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
        layout.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 100));
        for (int i = 0; i < 6; i++) layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 39));
        layout.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
        layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 24));
        Controls.Add(layout);

        AddRow(layout, 0, "프로젝트 폴더", project, "폴더 선택", ChooseProject);
        AddRow(layout, 1, "BIN 파일", binary, "파일 선택", ChooseBinary);
        AddRow(layout, 2, "플래시 주소", address, null, null);
        AddRow(layout, 3, "CubeIDE 실행 파일", ide, "파일 선택", ChooseIde);
        AddRow(layout, 4, "Programmer CLI", programmer, "파일 선택", ChooseProgrammer);

        var buttons = new FlowLayoutPanel { Dock = DockStyle.Fill };
        build.Text = "빌드 (Debug)";
        build.AutoSize = true;
        build.Click += async (s, e) => await BuildProject();
        flash.Text = "플래시";
        flash.AutoSize = true;
        flash.Click += async (s, e) => await FlashBinary();
        buildFlash.Text = "빌드+플래시";
        buildFlash.AutoSize = true;
        buildFlash.Click += async (s, e) => { if (await BuildProject()) await FlashBinary(); };
        buttons.Controls.Add(build);
        buttons.Controls.Add(flash);
        buttons.Controls.Add(buildFlash);
        layout.Controls.Add(buttons, 1, 5);
        layout.SetColumnSpan(buttons, 2);

        log.Multiline = true;
        log.ReadOnly = true;
        log.ScrollBars = ScrollBars.Both;
        log.WordWrap = false;
        log.Dock = DockStyle.Fill;
        layout.Controls.Add(log, 0, 6);
        layout.SetColumnSpan(log, 3);
        var hint = new Label { Text = "빌드: STM32CubeIDE Debug 구성  |  플래시: ST-LINK / SWD  |  빌드+플래시: 빌드 성공 시 바로 플래시", AutoSize = true };
        layout.Controls.Add(hint, 0, 7);
        layout.SetColumnSpan(hint, 3);

        address.Text = "0x08000000";
        ide.Text = FindIde() ?? "";
        programmer.Text = FindProgrammer(ide.Text) ?? "";
        project.TextChanged += (s, e) => binary.Text = "";
        string parent = Path.GetFullPath(Path.Combine(AppDomain.CurrentDomain.BaseDirectory, ".."));
        if (File.Exists(Path.Combine(parent, ".project"))) SetProject(parent);
        if (ide.Text.Length == 0) Append("STM32CubeIDE를 찾지 못했습니다. 실행 파일을 선택하세요.");
        if (programmer.Text.Length == 0) Append("STM32CubeProgrammer CLI를 찾지 못했습니다. 실행 파일을 선택하세요.");
        FormClosing += (s, e) => {
            if (busy) {
                e.Cancel = true;
                MessageBox.Show(this, "실행 중인 작업이 완료될 때까지 기다리세요.", Text);
            }
        };
    }

    private void AddRow(TableLayoutPanel layout, int row, string label, TextBox field, string buttonText, EventHandler click)
    {
        layout.Controls.Add(new Label { Text = label, AutoSize = true, Anchor = AnchorStyles.Left }, 0, row);
        field.Dock = DockStyle.Fill;
        field.Margin = new Padding(3, 7, 3, 3);
        layout.Controls.Add(field, 1, row);
        inputs.Add(field);
        if (buttonText != null) {
            var button = new Button { Text = buttonText, Dock = DockStyle.Fill };
            button.Click += click;
            layout.Controls.Add(button, 2, row);
            inputs.Add(button);
        }
    }

    private static string FindOnPath(string name)
    {
        string path = Environment.GetEnvironmentVariable("PATH") ?? "";
        foreach (string part in path.Split(Path.PathSeparator)) {
            string dir = part.Trim().Trim('"');
            if (dir.Length == 0) continue;
            try {
                string candidate = Path.Combine(dir, name);
                if (File.Exists(candidate)) return candidate;
            } catch (ArgumentException) { }
        }
        return null;
    }

    private static string FindIde()
    {
        string onPath = FindOnPath("stm32cubeidec.exe");
        if (onPath != null) return onPath;
        string[] roots = { @"C:\ST", Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ProgramFiles), "STMicroelectronics") };
        foreach (string root in roots) {
            if (!Directory.Exists(root)) continue;
            foreach (string dir in Directory.GetDirectories(root, "STM32CubeIDE*").OrderByDescending(x => x)) {
                foreach (string sub in new[] { "", "STM32CubeIDE" }) {
                    string candidate = Path.Combine(dir, sub, "stm32cubeidec.exe");
                    if (File.Exists(candidate)) return candidate;
                }
            }
        }
        return null;
    }

    private static string FindProgrammer(string idePath)
    {
        string onPath = FindOnPath("STM32_Programmer_CLI.exe");
        if (onPath != null) return onPath;
        string programFiles = Environment.GetFolderPath(Environment.SpecialFolder.ProgramFiles);
        string standalone = Path.Combine(programFiles, "STMicroelectronics", "STM32Cube", "STM32CubeProgrammer", "bin", "STM32_Programmer_CLI.exe");
        if (File.Exists(standalone)) return standalone;
        if (!File.Exists(idePath)) return null;
        string plugins = Path.Combine(Path.GetDirectoryName(idePath), "plugins");
        if (!Directory.Exists(plugins)) return null;
        foreach (string dir in Directory.GetDirectories(plugins, "com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32*").OrderByDescending(x => x)) {
            string candidate = Path.Combine(dir, "tools", "bin", "STM32_Programmer_CLI.exe");
            if (File.Exists(candidate)) return candidate;
        }
        return null;
    }

    private void SetProject(string path)
    {
        project.Text = path;
        binary.Text = "";
        try {
            string name = ReadProjectName(path);
            string output = Path.Combine(path, "Debug", name + ".bin");
            if (File.Exists(output)) binary.Text = output;
        } catch (Exception ex) {
            Append("프로젝트 정보 확인 실패: " + ex.Message);
        }
    }

    private static string ReadProjectName(string path)
    {
        string file = Path.Combine(path, ".project");
        if (!File.Exists(file) || !File.Exists(Path.Combine(path, ".cproject")))
            throw new InvalidOperationException("STM32CubeIDE 프로젝트의 .project 및 .cproject 파일이 필요합니다.");
        var nameElement = XDocument.Load(file).Root.Element("name");
        string name = nameElement == null ? "" : nameElement.Value.Trim();
        if (name.Length == 0 || name.IndexOfAny(Path.GetInvalidFileNameChars()) >= 0)
            throw new InvalidOperationException(".project의 프로젝트 이름이 올바르지 않습니다.");
        return name;
    }

    private void ChooseProject(object sender, EventArgs e)
    {
        using (var dialog = new FolderBrowserDialog { Description = "STM32CubeIDE 프로젝트 폴더 선택", SelectedPath = project.Text }) {
            if (dialog.ShowDialog(this) == DialogResult.OK) SetProject(dialog.SelectedPath);
        }
    }

    private void ChooseBinary(object sender, EventArgs e)
    {
        using (var dialog = new OpenFileDialog { Filter = "BIN 파일 (*.bin)|*.bin", CheckFileExists = true, FileName = binary.Text }) {
            if (dialog.ShowDialog(this) == DialogResult.OK) binary.Text = dialog.FileName;
        }
    }

    private void ChooseIde(object sender, EventArgs e)
    {
        using (var dialog = new OpenFileDialog { Filter = "STM32CubeIDE 콘솔 실행 파일|stm32cubeidec.exe", CheckFileExists = true }) {
            if (dialog.ShowDialog(this) == DialogResult.OK) {
                ide.Text = dialog.FileName;
                string found = FindProgrammer(ide.Text);
                if (found != null) programmer.Text = found;
            }
        }
    }

    private void ChooseProgrammer(object sender, EventArgs e)
    {
        using (var dialog = new OpenFileDialog { Filter = "STM32CubeProgrammer CLI|STM32_Programmer_CLI.exe", CheckFileExists = true }) {
            if (dialog.ShowDialog(this) == DialogResult.OK) programmer.Text = dialog.FileName;
        }
    }

    private async Task<bool> BuildProject()
    {
        if (busy) return false;
        try {
            string folder = Path.GetFullPath(project.Text.Trim());
            string name = ReadProjectName(folder);
            string executable = ide.Text.Trim();
            if (!File.Exists(executable)) throw new InvalidOperationException("stm32cubeidec.exe를 선택하세요.");
            string workspace = Path.Combine(Path.GetTempPath(), "stlink-build-" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(workspace);
            SetBusy(true);
            binary.Text = "";
            try {
                Append("빌드 시작: " + folder);
                string args = "--launcher.suppressErrors -nosplash -application org.eclipse.cdt.managedbuilder.core.headlessbuild -data " +
                    Quote(workspace) + " -no-indexer -printErrorMarkers -import " + Quote(folder) +
                    " -build " + Quote(Regex.Escape(name) + "/Debug");
                ProcessResult result = await RunProcess(executable, args, folder);
                if (result.ExitCode != 0) {
                    if (!OnlyLinkerNoteMarkers(result))
                        throw new InvalidOperationException("빌드 실패 (종료 코드 " + result.ExitCode + "). 로그를 확인하세요.");
                    Append("CubeIDE가 링커 안내 메시지를 오류로 잘못 분류했습니다. 다른 오류는 없습니다.");
                }
                string output = Path.Combine(folder, "Debug", name + ".bin");
                if (!File.Exists(output)) throw new InvalidOperationException("빌드가 종료됐지만 Debug BIN 파일이 없습니다: " + output);
                binary.Text = output;
                Append("빌드 완료: " + output);
                return true;
            } finally {
                try { Directory.Delete(workspace, true); }
                catch (IOException ex) { Append("임시 작업 공간 정리 실패: " + ex.Message); }
                catch (UnauthorizedAccessException ex) { Append("임시 작업 공간 정리 실패: " + ex.Message); }
                SetBusy(false);
            }
        } catch (Exception ex) {
            ShowError(ex.Message);
            return false;
        }
    }

    private async Task FlashBinary()
    {
        if (busy) return;
        try {
            string file = Path.GetFullPath(binary.Text.Trim());
            string executable = programmer.Text.Trim();
            if (!File.Exists(file) || !String.Equals(Path.GetExtension(file), ".bin", StringComparison.OrdinalIgnoreCase))
                throw new InvalidOperationException("유효한 BIN 파일을 선택하세요.");
            if (!File.Exists(executable)) throw new InvalidOperationException("STM32_Programmer_CLI.exe를 선택하세요.");
            string text = address.Text.Trim();
            uint value;
            if (!text.StartsWith("0x", StringComparison.OrdinalIgnoreCase) ||
                !UInt32.TryParse(text.Substring(2), System.Globalization.NumberStyles.AllowHexSpecifier, null, out value))
                throw new InvalidOperationException("플래시 주소는 0x08000000 같은 16진수로 입력하세요.");
            string confirmedAddress = "0x" + value.ToString("X8");
            if (MessageBox.Show(this, "선택한 BIN을 대상 장치에 기록합니다.\n기존 펌웨어가 덮어써집니다.\n\n" + file +
                "\n주소: " + confirmedAddress + "\n\n계속하시겠습니까?", "플래시 확인", MessageBoxButtons.YesNo, MessageBoxIcon.Warning) != DialogResult.Yes) return;
            SetBusy(true);
            try {
                Append("플래시 시작: " + file + " @ " + confirmedAddress);
                ProcessResult result = await RunProcess(executable, "-c port=SWD -w " + Quote(file) + " " + confirmedAddress + " -v -rst", Path.GetDirectoryName(executable));
                if (result.ExitCode != 0) throw new InvalidOperationException("플래시 실패 (종료 코드 " + result.ExitCode + "). 로그를 확인하세요.");
                Append("플래시 및 검증 완료.");
            } finally { SetBusy(false); }
        } catch (Exception ex) {
            ShowError(ex.Message);
        }
    }

    private static string Quote(string value)
    {
        return "\"" + value + (value.EndsWith("\\", StringComparison.Ordinal) ? "\\" : "") + "\"";
    }

    private sealed class ProcessResult
    {
        public int ExitCode;
        public readonly List<string> Output = new List<string>();
        public readonly List<string> Errors = new List<string>();
    }

    private static bool OnlyLinkerNoteMarkers(ProcessResult result)
    {
        var markers = result.Errors.Where(line => line.StartsWith("Marker [", StringComparison.Ordinal)).ToArray();
        return result.ExitCode == 1 && markers.Length > 0 &&
            result.Output.Any(line => line.Contains("Headless build encountered errors")) &&
            result.Output.Any(line => line.Contains("Build Failed.")) &&
            markers.All(line => line.Contains("libc_nano.a(") &&
                line.Contains(": note: the message above does not take linker garbage collection into account")) &&
            !result.Output.Concat(result.Errors).Any(line =>
                Regex.IsMatch(line, @"(^|:\s)(fatal error|error):|make(?:\[\d+\])?: \*\*\*", RegexOptions.IgnoreCase));
    }

    private Task<ProcessResult> RunProcess(string executable, string args, string workingDirectory)
    {
        return Task.Run(() => {
            var result = new ProcessResult();
            var start = new ProcessStartInfo(executable, args) {
                WorkingDirectory = workingDirectory, UseShellExecute = false, CreateNoWindow = true,
                RedirectStandardOutput = true, RedirectStandardError = true
            };
            using (var process = new Process { StartInfo = start }) {
                process.OutputDataReceived += (s, e) => { if (e.Data != null) { result.Output.Add(e.Data); Append(e.Data); } };
                process.ErrorDataReceived += (s, e) => { if (e.Data != null) { result.Errors.Add(e.Data); Append(e.Data); } };
                process.Start();
                process.BeginOutputReadLine();
                process.BeginErrorReadLine();
                process.WaitForExit();
                result.ExitCode = process.ExitCode;
                return result;
            }
        });
    }

    private void SetBusy(bool value)
    {
        busy = value;
        build.Enabled = !value;
        flash.Enabled = !value;
        buildFlash.Enabled = !value;
        foreach (Control input in inputs) input.Enabled = !value;
    }

    private void Append(string text)
    {
        if (InvokeRequired) {
            BeginInvoke(new Action<string>(Append), text);
            return;
        }
        log.AppendText(text + Environment.NewLine);
    }

    private void ShowError(string message)
    {
        Append("오류: " + message);
        MessageBox.Show(this, message, "오류", MessageBoxButtons.OK, MessageBoxIcon.Error);
    }
}
