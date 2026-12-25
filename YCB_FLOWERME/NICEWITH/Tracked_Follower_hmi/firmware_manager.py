from __future__ import annotations

import http.client
import ipaddress
import json
import os
import queue
import re
import socket
import subprocess
import sys
import threading
import time
import winreg
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
from urllib.parse import urlsplit

OTA_CHUNK_SIZE = 64 * 1024
OTA_TIMEOUT_SECONDS = 330
OTA_DISCOVERY_PORT = 42176
OTA_DISCOVERY_PROBE = b"TRACKED_HMI_OTA_DISCOVER_V1"
OTA_DISCOVERY_REPLY = b"TRACKED_HMI_OTA_V1|"


@dataclass(frozen=True)
class OtaDevice:
    address: str
    version: str

    def label(self) -> str:
        return f"P4  {self.address}  / FW {self.version}"


def ota_broadcast_addresses() -> list[str]:
    result = subprocess.run(
        [
            "powershell.exe", "-NoLogo", "-NoProfile", "-Command",
            "Get-NetIPAddress -AddressFamily IPv4 -ErrorAction Stop | "
            "Select-Object IPAddress,PrefixLength | ConvertTo-Json -Compress",
        ],
        capture_output=True,
        text=True,
        check=True,
        timeout=15,
        creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
    )
    interfaces = json.loads(result.stdout)
    if isinstance(interfaces, dict):
        interfaces = [interfaces]
    if not isinstance(interfaces, list):
        raise ValueError("Windows IPv4 네트워크 정보를 읽지 못했습니다.")
    addresses = {"255.255.255.255"}
    for interface in interfaces:
        network = ipaddress.IPv4Interface(
            f"{interface['IPAddress']}/{interface['PrefixLength']}"
        )
        if not network.ip.is_loopback and network.network.prefixlen < 31:
            addresses.add(str(network.network.broadcast_address))
    return sorted(addresses)


def discover_ota_devices() -> list[OtaDevice]:
    found: dict[str, OtaDevice] = {}
    broadcasts = ota_broadcast_addresses()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as client:
        client.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        client.bind(("", 0))
        for _attempt in range(3):
            for broadcast in broadcasts:
                client.sendto(OTA_DISCOVERY_PROBE, (broadcast, OTA_DISCOVERY_PORT))
            deadline = time.monotonic() + 0.5
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                client.settimeout(min(0.25, remaining))
                try:
                    packet, peer = client.recvfrom(256)
                except socket.timeout:
                    break
                if peer[1] != OTA_DISCOVERY_PORT or not packet.startswith(
                    OTA_DISCOVERY_REPLY
                ):
                    continue
                try:
                    version = packet[len(OTA_DISCOVERY_REPLY):].decode("ascii").strip()
                except UnicodeDecodeError:
                    continue
                if 1 <= len(version) <= 31:
                    found[peer[0]] = OtaDevice(peer[0], version)
    return sorted(found.values(), key=lambda device: ipaddress.IPv4Address(device.address))


@dataclass(frozen=True)
class Project:
    label: str
    directory: str
    toolchain: str
    build_directory: str | None = None


PROJECT_GROUPS: dict[str, tuple[Project, ...]] = {
    "P4 / C6": (
        Project(
            "esp32p4_controller",
            "esp32p4_controller",
            "idf",
        ),
    ),
    "Anchor": (
        Project("anchor_robot (Anchor)", "anchor_robot", "platformio"),
    ),
    "Tag": (
        Project("tag_target (Tag)", "tag_target", "platformio"),
    ),
}

ACTION_LABELS = {
    "build": "빌드",
    "flash": "플래시",
    "build_flash": "빌드 + 플래시",
}


class OtaUploadError(RuntimeError):
    pass


def parse_ota_target(value: str) -> tuple[str, int]:
    target = value.strip()
    if not target:
        raise ValueError("P4 OTA 화면에 표시된 IP 주소를 입력해 주세요.")
    if "://" not in target:
        target = f"http://{target}"
    try:
        parsed = urlsplit(target)
    except ValueError as error:
        raise ValueError("유효한 IPv4 주소와 포트를 입력해 주세요.") from error
    if parsed.scheme.lower() != "http":
        raise ValueError("P4 OTA는 HTTP 주소만 지원합니다.")
    if parsed.username is not None or parsed.password is not None:
        raise ValueError("사용자 정보가 포함된 주소는 사용할 수 없습니다.")
    if parsed.path not in ("", "/") or parsed.query or parsed.fragment:
        raise ValueError("IP 주소와 선택적 포트만 입력해 주세요.")
    hostname = parsed.hostname
    if not hostname:
        raise ValueError("유효한 P4 IP 주소를 입력해 주세요.")
    try:
        address = ipaddress.IPv4Address(hostname)
        parsed_port = parsed.port
    except ValueError as error:
        raise ValueError("유효한 IPv4 주소와 포트를 입력해 주세요.") from error
    port = parsed_port if parsed_port is not None else 80
    if not 1 <= port <= 65535:
        raise ValueError("포트는 1~65535 범위로 입력해 주세요.")
    return str(address), port


def upload_ota_firmware(
    target: str,
    firmware_path: Path,
    on_progress: Callable[[int], None] | None = None,
) -> str:
    host, port = parse_ota_target(target)
    if firmware_path.suffix.lower() != ".bin":
        raise ValueError("P4 앱 바이너리(.bin) 파일을 선택해 주세요.")
    file_size = firmware_path.stat().st_size
    if file_size <= 0:
        raise ValueError("선택한 펌웨어 파일이 비어 있습니다.")

    connection = http.client.HTTPConnection(
        host, port, timeout=OTA_TIMEOUT_SECONDS
    )
    response_ready = threading.Event()
    responses: queue.Queue[
        tuple[int, str, str] | OSError | http.client.HTTPException
    ] = queue.Queue(maxsize=1)
    response_thread: threading.Thread | None = None
    try:
        connection.putrequest("POST", "/update")
        connection.putheader("Content-Type", "application/octet-stream")
        connection.putheader("Content-Length", str(file_size))
        connection.putheader("Connection", "close")
        connection.endheaders()

        def read_response() -> None:
            try:
                response = connection.getresponse()
                status = response.status
                reason = response.reason or ""
                try:
                    body = response.read(4096).decode(
                        "utf-8", errors="replace"
                    ).strip()
                except (OSError, http.client.HTTPException):
                    body = ""
                responses.put((status, reason, body))
            except (OSError, http.client.HTTPException) as error:
                responses.put(error)
            finally:
                response_ready.set()

        response_thread = threading.Thread(target=read_response, daemon=True)
        response_thread.start()
        sent = 0
        last_progress = -1
        send_error: OSError | http.client.HTTPException | None = None
        try:
            with firmware_path.open("rb") as firmware:
                while sent < file_size and not response_ready.is_set():
                    chunk = firmware.read(min(OTA_CHUNK_SIZE, file_size - sent))
                    if not chunk:
                        raise OtaUploadError(
                            "업로드 중 펌웨어 파일 크기가 변경되었습니다."
                        )
                    connection.send(chunk)
                    sent += len(chunk)
                    progress = sent * 100 // file_size
                    if on_progress and progress != last_progress:
                        on_progress(progress)
                        last_progress = progress
        except (OSError, http.client.HTTPException) as error:
            send_error = error

        wait_seconds = 5 if send_error else OTA_TIMEOUT_SECONDS
        if not response_ready.wait(wait_seconds):
            if send_error:
                raise OtaUploadError(
                    f"P4가 업로드 연결을 종료했습니다: {send_error}"
                ) from send_error
            raise TimeoutError("P4 OTA 서버 응답 시간이 초과되었습니다.")
        if response_thread is not None:
            response_thread.join()
        response_result = responses.get_nowait()
        if isinstance(response_result, Exception):
            if send_error:
                raise OtaUploadError(
                    f"업로드 중 연결이 끊겼고 P4 응답을 읽지 못했습니다: {send_error}"
                ) from send_error
            raise response_result
        status, reason, body = response_result
        if status != 200:
            detail = body or reason
            raise OtaUploadError(f"HTTP {status}: {detail}")
        return body
    finally:
        connection.close()
        if response_thread is not None and response_thread.is_alive():
            response_thread.join(timeout=1)


def workspace_root() -> Path:
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parent


def serial_ports() -> list[str]:
    ports: set[str] = set()
    with winreg.OpenKey(
        winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM"
    ) as key:
        for index in range(winreg.QueryInfoKey(key)[1]):
            _, value, _ = winreg.EnumValue(key, index)
            if isinstance(value, str) and re.fullmatch(r"COM\d+", value, re.I):
                ports.add(value.upper())
    return sorted(ports, key=lambda port: int(port[3:]))


def idf_export_script() -> Path:
    candidates: list[Path] = []
    idf_path = os.environ.get("IDF_PATH")
    if idf_path:
        candidates.append(Path(idf_path) / "export.ps1")
    candidates.extend(
        (
            Path.home() / "esp-idf-v5.5.3" / "export.ps1",
            Path.home() / "esp-idf" / "export.ps1",
        )
    )
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(
        "ESP-IDF export.ps1을 찾을 수 없습니다. IDF_PATH를 설정하거나 "
        "ESP-IDF를 사용자 폴더에 설치해 주세요."
    )


def platformio_executable() -> Path:
    candidates = (
        Path.home() / ".platformio" / "penv" / "Scripts" / "pio.exe",
        Path.home() / ".platformio" / "penv" / "Scripts" / "platformio.exe",
    )
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(
        "PlatformIO CLI를 찾을 수 없습니다. PlatformIO를 설치해 주세요."
    )


def powershell_quote(value: str) -> str:
    return "'" + value.replace("'", "''") + "'"


def resolve_tag_ota_address(hostname: str = "uwb-tag.local") -> str:
    """Resolve only the TAG ArduinoOTA mDNS hostname to an IPv4 address."""
    addresses = socket.getaddrinfo(hostname, 3232, socket.AF_INET, socket.SOCK_STREAM)
    if not addresses:
        raise OSError(f"{hostname}의 IPv4 주소를 찾지 못했습니다.")
    return addresses[0][4][0]


def tag_ota_command(action: str, address: str | None = None) -> list[str]:
    script = workspace_root() / "tag_target" / "ota.ps1"
    if not script.is_file():
        raise FileNotFoundError(f"TAG OTA 스크립트를 찾을 수 없습니다: {script}")
    action_map = {
        "build": "Build",
        "flash": "OtaFlash",
        "build_flash": "Ota",
    }
    if action not in action_map:
        raise ValueError(f"지원하지 않는 TAG OTA 작업입니다: {action}")
    if action != "build" and not address:
        raise ValueError("먼저 TAG 검색을 실행하거나 TAG IP를 입력해 주세요.")
    command = [
        "powershell.exe", "-NoLogo", "-NoProfile", "-ExecutionPolicy", "Bypass",
        "-File", str(script), "-Action", action_map[action],
    ]
    if address:
        command.extend(("-Address", address))
    return command


def command_for(project: Project, action: str, port: str | None) -> list[str]:
    project_dir = workspace_root() / project.directory
    if not project_dir.is_dir():
        raise FileNotFoundError(f"프로젝트 폴더를 찾을 수 없습니다: {project_dir}")
    if action in ("flash", "build_flash") and not port:
        raise ValueError("플래시에 사용할 UART 포트를 선택해 주세요.")

    if project.toolchain == "idf":
        export_script = idf_export_script()
        arguments = ["-B", project.build_directory or "build"]
        if action == "build":
            arguments.append("build")
        elif action == "flash":
            arguments.extend(("-p", port or "", "flash"))
        else:
            arguments.extend(("-p", port or "", "build", "flash"))
        idf_arguments = " ".join(powershell_quote(arg) for arg in arguments)
        powershell_command = f". {powershell_quote(str(export_script))}; "
        if action in ("build", "build_flash"):
            c6_script = project_dir / "tools" / "build_c6_relay.ps1"
            powershell_command += (
                f"& {powershell_quote(str(c6_script))} -IdfPath $env:IDF_PATH; "
                "if (-not $?) { exit 1 }; "
            )
        powershell_command += f"idf.py {idf_arguments}; exit $LASTEXITCODE"
        return [
            "powershell.exe",
            "-NoLogo",
            "-NoProfile",
            "-ExecutionPolicy",
            "Bypass",
            "-Command",
            powershell_command,
        ]

    pio = platformio_executable()
    command = [str(pio), "run", "--project-dir", str(project_dir)]
    if action == "build":
        return command
    command.extend(("--target", "upload", "--upload-port", port or ""))
    return command


class FirmwareManager:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.events: queue.Queue[tuple[str, object]] = queue.Queue()
        self.running = False
        self.port_boxes: list[ttk.Combobox] = []
        self.action_buttons: list[ttk.Button] = []
        self.ota_target_entry: ttk.Entry | None = None
        self.ota_device_box: ttk.Combobox | None = None
        self.ota_devices: list[OtaDevice] = []
        self.ota_progress = tk.IntVar(value=0)
        self.tag_ota_target_entry: ttk.Entry | None = None
        self.anchor_ota_target_entry: ttk.Entry | None = None
        self.anchor_ota_role_box: ttk.Combobox | None = None

        root.title("YCB 펌웨어 빌드 / 플래시 / OTA")
        root.geometry("920x680")
        root.minsize(780, 560)

        frame = ttk.Frame(root, padding=16)
        frame.pack(fill=tk.BOTH, expand=True)
        ttk.Label(
            frame,
            text="YCB 펌웨어 도구",
            font=("맑은 고딕", 18, "bold"),
        ).pack(anchor=tk.W)
        ttk.Label(
            frame,
            text="장치를 선택한 뒤 Serial(USB) 또는 Wi-Fi OTA 작업을 실행하세요.",
        ).pack(anchor=tk.W, pady=(2, 12))

        self.tabs = ttk.Notebook(frame)
        self.tabs.pack(fill=tk.X, expand=False)
        for group, projects in PROJECT_GROUPS.items():
            self._add_tab(group, projects)

        ttk.Label(frame, text="실행 로그").pack(anchor=tk.W, pady=(12, 4))
        self.log = tk.Text(frame, height=14, wrap=tk.WORD, state=tk.DISABLED)
        self.log.pack(fill=tk.BOTH, expand=True)
        scrollbar = ttk.Scrollbar(self.log, command=self.log.yview)
        self.log.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        self.status = tk.StringVar(value="준비")
        ttk.Label(frame, textvariable=self.status).pack(anchor=tk.W, pady=(8, 0))

        self.refresh_ports()
        self.root.after(100, self._drain_events)

    def _add_tab(self, group: str, projects: tuple[Project, ...]) -> None:
        tab = ttk.Frame(self.tabs, padding=14)
        self.tabs.add(tab, text=group)

        serial = ttk.LabelFrame(tab, text="Serial (USB)", padding=10)
        serial.grid(row=0, column=0, sticky=tk.EW)
        ttk.Label(serial, text="프로젝트").grid(row=0, column=0, sticky=tk.W, padx=(0, 8))
        project_box = ttk.Combobox(
            serial,
            state="readonly",
            values=[project.label for project in projects],
            width=30,
        )
        project_box.current(0)
        project_box.grid(row=0, column=1, sticky=tk.EW, padx=(0, 12))
        ttk.Label(serial, text="UART 포트").grid(row=0, column=2, sticky=tk.W, padx=(0, 8))
        port_box = ttk.Combobox(serial, state="readonly", width=11)
        port_box.grid(row=0, column=3, sticky=tk.EW, padx=(0, 8))
        self.port_boxes.append(port_box)
        refresh_button = ttk.Button(serial, text="포트 새로고침", command=self.refresh_ports)
        refresh_button.grid(row=0, column=4, sticky=tk.EW)
        self.action_buttons.append(refresh_button)
        project_box.bind(
            "<<ComboboxSelected>>",
            lambda _event, box=project_box, options=projects: self._show_project_path(
                options[box.current()]
            ),
        )

        button_row = ttk.Frame(serial)
        button_row.grid(row=1, column=0, columnspan=5, sticky=tk.W, pady=(10, 0))
        for action, label in ACTION_LABELS.items():
            button = ttk.Button(
                button_row,
                text=label,
                command=lambda selected=action, box=project_box, options=projects,
                port=port_box, category=group: self._start(
                    category, options[box.current()], selected, port.get()
                ),
            )
            button.pack(side=tk.LEFT, padx=(0, 8))
            self.action_buttons.append(button)
        serial.columnconfigure(1, weight=1)

        if group == "P4 / C6":
            ota_panel = ttk.LabelFrame(tab, text="Wi-Fi OTA", padding=10)
            ota_panel.grid(row=1, column=0, sticky=tk.EW, pady=(12, 0))
            discovery_row = ttk.Frame(ota_panel)
            discovery_row.grid(row=0, column=0, sticky=tk.EW)
            ttk.Label(discovery_row, text="검색된 P4").pack(side=tk.LEFT, padx=(0, 8))
            self.ota_device_box = ttk.Combobox(
                discovery_row, state="readonly", width=43
            )
            self.ota_device_box.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 8))
            self.ota_device_box.bind("<<ComboboxSelected>>", self._select_ota_device)
            scan_button = ttk.Button(
                discovery_row, text="P4 검색", command=self._start_ota_scan
            )
            scan_button.pack(side=tk.LEFT)
            self.action_buttons.append(scan_button)
            ota_row = ttk.Frame(ota_panel)
            ota_row.grid(row=1, column=0, sticky=tk.W, pady=(10, 0))
            ttk.Label(ota_row, text="대상 IP").pack(side=tk.LEFT, padx=(0, 8))
            self.ota_target_entry = ttk.Entry(ota_row, width=28)
            self.ota_target_entry.pack(side=tk.LEFT, padx=(0, 8))
            for text, action in (
                ("빌드", "build"),
                ("플래시", "flash"),
                ("빌드 + 플래시", "build_flash"),
            ):
                ota_button = ttk.Button(
                    ota_row, text=text,
                    command=lambda selected=action: self._start_p4_ota_action(selected),
                )
                ota_button.pack(side=tk.LEFT, padx=(0, 6))
                self.action_buttons.append(ota_button)
            ttk.Progressbar(
                ota_panel, variable=self.ota_progress, maximum=100
            ).grid(row=2, column=0, sticky=tk.EW, pady=(10, 0))
            ttk.Label(
                ota_panel,
                text="C6 릴레이는 P4 빌드에 자동 포함되며 P4 시작 시 필요하면 자동 업데이트됩니다.",
            ).grid(row=3, column=0, sticky=tk.W, pady=(8, 0))
            ota_panel.columnconfigure(0, weight=1)
        if group == "Tag":
            tag_ota_row = ttk.LabelFrame(tab, text="Wi-Fi OTA", padding=10)
            tag_ota_row.grid(row=1, column=0, sticky=tk.EW, pady=(12, 0))
            ttk.Label(tag_ota_row, text="TAG IP").pack(side=tk.LEFT, padx=(0, 8))
            self.tag_ota_target_entry = ttk.Entry(tag_ota_row, width=18)
            self.tag_ota_target_entry.pack(side=tk.LEFT, padx=(0, 8))
            for text, command in (
                ("검색", self._start_tag_ota_scan),
                ("빌드", lambda: self._start_tag_ota_action("build")),
                ("플래시", lambda: self._start_tag_ota_action("flash")),
                ("빌드 + 플래시", lambda: self._start_tag_ota_action("build_flash")),
            ):
                button = ttk.Button(tag_ota_row, text=text, command=command)
                button.pack(side=tk.LEFT, padx=(0, 6))
                self.action_buttons.append(button)
        if group == "Anchor":
            anchor_ota_row = ttk.LabelFrame(tab, text="Wi-Fi OTA", padding=10)
            anchor_ota_row.grid(row=1, column=0, sticky=tk.EW, pady=(12, 0))
            ttk.Label(anchor_ota_row, text="대상 장치").pack(side=tk.LEFT, padx=(0, 6))
            self.anchor_ota_role_box = ttk.Combobox(
                anchor_ota_row, state="readonly", width=5, values=("A0", "A1", "A2")
            )
            self.anchor_ota_role_box.current(0)
            self.anchor_ota_role_box.pack(side=tk.LEFT, padx=(0, 6))
            self.anchor_ota_target_entry = ttk.Entry(anchor_ota_row, width=16)
            self.anchor_ota_target_entry.pack(side=tk.LEFT, padx=(0, 8))
            for text, command in (
                ("검색", self._start_anchor_ota_scan),
                ("빌드", lambda: self._start_anchor_ota_action("build")),
                ("플래시", lambda: self._start_anchor_ota_action("flash")),
                ("빌드 + 플래시", lambda: self._start_anchor_ota_action("build_flash")),
            ):
                button = ttk.Button(anchor_ota_row, text=text, command=command)
                button.pack(side=tk.LEFT, padx=(0, 6))
                self.action_buttons.append(button)
            ttk.Label(
                tab, text="A0/A1/A2는 동일한 통합 펌웨어를 사용하며 GPIO로 역할이 결정됩니다."
            ).grid(row=2, column=0, sticky=tk.W, pady=(8, 0))
        tab.columnconfigure(0, weight=1)

    def _start_p4_ota_action(self, action: str) -> None:
        if self.running:
            return
        project = PROJECT_GROUPS["P4 / C6"][0]
        if action == "build":
            self._start("P4 OTA", project, "build", "")
            return
        if self.ota_target_entry is None:
            return
        target = self.ota_target_entry.get().strip()
        try:
            host, port = parse_ota_target(target)
        except ValueError as error:
            messagebox.showerror("P4 OTA 주소", str(error))
            return
        firmware = workspace_root() / "esp32p4_controller" / "build" / "esp32p4_controller.bin"
        if action == "flash" and not firmware.is_file():
            messagebox.showerror("P4 OTA 펌웨어", f"먼저 빌드해 주세요.\n{firmware}")
            return
        if not messagebox.askyesno(
            "P4 OTA 확인", f"P4 {host}에 {ACTION_LABELS[action]} 작업을 실행하시겠습니까?"
        ):
            return
        self.running = True
        for button in self.action_buttons:
            button.configure(state=tk.DISABLED)
        self.ota_progress.set(0)
        self.status.set(f"P4 OTA: {ACTION_LABELS[action]} 실행 중...")
        self._append_log(f"\n[P4 / OTA] {ACTION_LABELS[action]} 시작 ({host})")
        threading.Thread(
            target=self._run_p4_ota_action,
            args=(action, project, f"http://{host}:{port}", firmware), daemon=True,
        ).start()

    def _run_p4_ota_action(
        self, action: str, project: Project, target: str, firmware: Path
    ) -> None:
        try:
            if action == "build_flash":
                command = command_for(project, "build", None)
                self.events.put(("command", command))
                process = subprocess.Popen(
                    command, cwd=workspace_root() / project.directory,
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                    encoding="utf-8", errors="replace", bufsize=1,
                    creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
                )
                if process.stdout is not None:
                    for line in process.stdout:
                        self.events.put(("line", line.rstrip()))
                code = process.wait()
                if code != 0:
                    raise OtaUploadError(f"P4 빌드 실패 (종료 코드 {code})")
            body = upload_ota_firmware(
                target, firmware,
                lambda progress: self.events.put(("ota_progress", progress)),
            )
            self.events.put(("ota_done", body))
        except (OSError, http.client.HTTPException, OtaUploadError, ValueError) as error:
            self.events.put(("ota_error", str(error)))

    def _start_anchor_ota_scan(self) -> None:
        if self.running or self.anchor_ota_role_box is None:
            return
        role = self.anchor_ota_role_box.get().lower()
        self.running = True
        for button in self.action_buttons:
            button.configure(state=tk.DISABLED)
        self.status.set(f"Anchor {role.upper()} 검색 중...")
        threading.Thread(target=self._scan_anchor_ota, args=(role,), daemon=True).start()

    def _scan_anchor_ota(self, role: str) -> None:
        hostname = f"uwb-anchor-{role}.local"
        try:
            address = resolve_tag_ota_address(hostname)
            self.events.put(("anchor_ota_found", (role.upper(), address)))
        except OSError as error:
            self.events.put(("anchor_ota_error", f"{hostname}: {error}"))

    def _start_anchor_ota_action(self, action: str) -> None:
        if self.running:
            return
        address = self.anchor_ota_target_entry.get().strip() if self.anchor_ota_target_entry else ""
        if action != "build" and not address:
            messagebox.showerror("Anchor OTA 주소", "Anchor를 검색하거나 IP를 입력해 주세요.")
            return
        if action != "build" and not messagebox.askyesno(
            "Anchor OTA 확인", f"Anchor {address}에 {ACTION_LABELS[action]} 작업을 실행하시겠습니까?"
        ):
            return
        script = workspace_root() / "anchor_robot" / "ota.ps1"
        action_map = {"build": "Build", "flash": "OtaFlash", "build_flash": "Ota"}
        command = ["powershell.exe", "-NoLogo", "-NoProfile", "-ExecutionPolicy", "Bypass",
                   "-File", str(script), "-Action", action_map[action]]
        if address:
            command.extend(("-Address", address))
        self.running = True
        for button in self.action_buttons:
            button.configure(state=tk.DISABLED)
        self.status.set(f"Anchor OTA: {ACTION_LABELS[action]} 실행 중...")
        self.events.put(("command", command))
        threading.Thread(
            target=self._run_command,
            args=(command, PROJECT_GROUPS["Anchor"][0]), daemon=True,
        ).start()

    def _start_tag_ota_scan(self) -> None:
        if self.running:
            return
        self.running = True
        for button in self.action_buttons:
            button.configure(state=tk.DISABLED)
        self.status.set("TAG(uwb-tag.local) 검색 중...")
        self._append_log("\n[TAG / OTA] uwb-tag.local IPv4 검색 시작")
        threading.Thread(target=self._scan_tag_ota, daemon=True).start()

    def _scan_tag_ota(self) -> None:
        try:
            self.events.put(("tag_ota_found", resolve_tag_ota_address()))
        except OSError as error:
            self.events.put(("tag_ota_error", str(error)))

    def _start_tag_ota_action(self, action: str) -> None:
        if self.running:
            return
        address = self.tag_ota_target_entry.get().strip() if self.tag_ota_target_entry else ""
        if action != "build" and not address:
            messagebox.showerror("TAG OTA 주소", "검색을 실행하거나 TAG IP를 입력해 주세요.")
            return
        if action != "build" and not messagebox.askyesno(
            "TAG OTA 확인",
            f"TAG {address}에 {ACTION_LABELS[action]} 작업을 실행하시겠습니까?\n"
            "업데이트 중에는 TAG 전원을 끄지 마세요.",
        ):
            return
        try:
            command = tag_ota_command(action, address or None)
        except (FileNotFoundError, ValueError) as error:
            messagebox.showerror("TAG OTA 준비 오류", str(error))
            return
        project = PROJECT_GROUPS["Tag"][0]
        self.running = True
        for button in self.action_buttons:
            button.configure(state=tk.DISABLED)
        self.status.set(f"TAG OTA: {ACTION_LABELS[action]} 실행 중...")
        self._append_log(f"\n[TAG / OTA] {ACTION_LABELS[action]} 시작 ({address or '로컬 빌드'})")
        self.events.put(("command", command))
        threading.Thread(target=self._run_command, args=(command, project), daemon=True).start()

    def _select_ota_device(self, _event: tk.Event | None = None) -> None:
        if self.ota_device_box is None or self.ota_target_entry is None:
            return
        index = self.ota_device_box.current()
        if 0 <= index < len(self.ota_devices):
            self.ota_target_entry.delete(0, tk.END)
            self.ota_target_entry.insert(0, self.ota_devices[index].address)

    def _start_ota_scan(self) -> None:
        if self.running:
            return
        self.running = True
        for button in self.action_buttons:
            button.configure(state=tk.DISABLED)
        self.status.set("같은 네트워크의 P4 검색 중...")
        self._append_log("\n[P4 / OTA] HmiOtaUpdater 호환 UDP 검색 시작")
        threading.Thread(target=self._scan_ota_devices, daemon=True).start()

    def _scan_ota_devices(self) -> None:
        try:
            self.events.put(("ota_devices", discover_ota_devices()))
        except (OSError, subprocess.SubprocessError, ValueError) as error:
            self.events.put(("ota_error", f"P4 검색 실패: {error}"))

    def _show_project_path(self, project: Project) -> None:
        self.status.set(f"선택 프로젝트: {workspace_root() / project.directory}")

    def refresh_ports(self) -> None:
        try:
            ports = serial_ports()
        except OSError as error:
            self._append_log(f"UART 포트 조회 실패: {error}")
            ports = []
        for box in self.port_boxes:
            previous = box.get()
            box.configure(values=ports)
            if previous in ports:
                box.set(previous)
            elif ports:
                box.current(0)
            else:
                box.set("")
        if ports:
            self.status.set(f"UART 포트 {len(ports)}개 검색됨")
        else:
            self.status.set("UART 포트 없음 - USB 연결 후 새로고침하세요")

    def _start(
        self, category: str, project: Project, action: str, port: str
    ) -> None:
        if self.running:
            return
        if action in ("flash", "build_flash"):
            if not port:
                messagebox.showerror("포트 선택", "플래시에 사용할 UART 포트를 선택하세요.")
                return
            confirmed = messagebox.askyesno(
                "플래시 확인",
                f"{project.label} 펌웨어를 {port}에 플래시하시겠습니까?",
            )
            if not confirmed:
                return
        try:
            command = command_for(project, action, port or None)
        except (FileNotFoundError, ValueError) as error:
            messagebox.showerror("실행 준비 오류", str(error))
            self.status.set("실행 준비 실패")
            return

        self.running = True
        for button in self.action_buttons:
            button.configure(state=tk.DISABLED)
        self.status.set(f"{category} / {project.label}: {ACTION_LABELS[action]} 실행 중...")
        self._append_log(f"\n[{category} / {project.label}] {ACTION_LABELS[action]} 시작")
        self.events.put(("command", command))
        thread = threading.Thread(
            target=self._run_command, args=(command, project), daemon=True
        )
        thread.start()

    def _start_ota(self) -> None:
        if self.running:
            return
        if self.ota_target_entry is None:
            messagebox.showerror("OTA 준비 오류", "P4 OTA 대상 입력란이 없습니다.")
            return
        target = self.ota_target_entry.get().strip()
        try:
            host, port = parse_ota_target(target)
        except ValueError as error:
            messagebox.showerror("OTA 주소 확인", str(error))
            return

        p4_directory = workspace_root() / PROJECT_GROUPS["P4 / C6"][0].directory
        build_directory = p4_directory / "build"
        selected_file = filedialog.askopenfilename(
            parent=self.root,
            title="P4 앱 펌웨어 선택",
            initialdir=str(build_directory if build_directory.is_dir() else p4_directory),
            initialfile="esp32p4_controller.bin",
            filetypes=(("P4 앱 바이너리", "*.bin"), ("모든 파일", "*.*")),
        )
        if not selected_file:
            return
        firmware_path = Path(selected_file)
        if firmware_path.suffix.lower() != ".bin":
            messagebox.showerror("펌웨어 파일", "P4 앱 바이너리(.bin)를 선택해 주세요.")
            return

        target_url = f"http://{host}" + (f":{port}" if port != 80 else "")
        confirmed = messagebox.askyesno(
            "P4 OTA 업데이트 확인",
            f"대상: {target_url}\n파일: {firmware_path.name}\n\n"
            "OTA 지원 펌웨어와 파티션이 P4에 설치되어 있어야 합니다. "
            "검색된 P4 또는 직접 입력한 IP가 맞는지 확인하세요. "
            "P4와 PC는 같은 서브넷이어야 합니다. 차량을 정지시키고 "
            "P4는 좌우 PWM 0 명령을 한 번 보낸 뒤 CAN 처리를 중지합니다. "
            "RPM·브레이크·CAN 수신 상태는 검사하지 않으므로 실제 정지를 확인하세요. "
            "업데이트 중에는 전원을 끄지 마세요.\n\n"
            "업로드를 시작하시겠습니까?",
            parent=self.root,
        )
        if not confirmed:
            return

        self.running = True
        for button in self.action_buttons:
            button.configure(state=tk.DISABLED)
        self.ota_target_entry.configure(state=tk.DISABLED)
        if self.ota_device_box is not None:
            self.ota_device_box.configure(state=tk.DISABLED)
        self.ota_progress.set(0)
        self.status.set("P4 OTA 업로드 시작...")
        self._append_log(
            f"\n[P4 / OTA] {firmware_path.name} -> {target_url} 업로드 시작"
        )
        thread = threading.Thread(
            target=self._run_ota_upload,
            args=(target_url, firmware_path),
            daemon=True,
        )
        thread.start()

    def _run_ota_upload(self, target: str, firmware_path: Path) -> None:
        try:
            body = upload_ota_firmware(
                target,
                firmware_path,
                lambda progress: self.events.put(("ota_progress", progress)),
            )
            self.events.put(("ota_done", body))
        except (OSError, http.client.HTTPException, OtaUploadError, ValueError) as error:
            self.events.put(("ota_error", str(error)))

    def _run_command(self, command: list[str], project: Project) -> None:
        try:
            cwd = workspace_root() / project.directory
            process = subprocess.Popen(
                command,
                cwd=cwd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                encoding="utf-8",
                errors="replace",
                bufsize=1,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
            if process.stdout is not None:
                for line in process.stdout:
                    self.events.put(("line", line.rstrip()))
            return_code = process.wait()
            self.events.put(("done", return_code))
        except OSError as error:
            self.events.put(("error", str(error)))

    def _drain_events(self) -> None:
        while True:
            try:
                event, value = self.events.get_nowait()
            except queue.Empty:
                break
            if event == "line":
                self._append_log(str(value))
            elif event == "command" and isinstance(value, list):
                self._append_log(f"명령: {' '.join(value)}")
            elif event == "ota_devices" and isinstance(value, list):
                self.ota_devices = [
                    device for device in value if isinstance(device, OtaDevice)
                ]
                if self.ota_device_box is not None:
                    self.ota_device_box.configure(
                        values=[device.label() for device in self.ota_devices]
                    )
                    self.ota_device_box.set("")
                    if self.ota_devices:
                        self.ota_device_box.current(0)
                        self._select_ota_device()
                self.running = False
                for button in self.action_buttons:
                    button.configure(state=tk.NORMAL)
                detail = (
                    f"P4 {len(self.ota_devices)}대 검색됨 - 기기를 선택하고 OTA 업데이트를 누르세요."
                    if self.ota_devices else
                    "P4 검색 결과 없음 - Wi-Fi 연결, 같은 서브넷, UDP 42176 방화벽을 확인하세요."
                )
                self.status.set(detail)
                self._append_log(detail)
            elif event == "tag_ota_found":
                self.running = False
                for button in self.action_buttons:
                    button.configure(state=tk.NORMAL)
                if self.tag_ota_target_entry is not None:
                    self.tag_ota_target_entry.delete(0, tk.END)
                    self.tag_ota_target_entry.insert(0, str(value))
                self.status.set(f"TAG 검색됨: {value}")
                self._append_log(f"TAG 검색됨: uwb-tag.local -> {value}:3232")
            elif event == "tag_ota_error":
                self.running = False
                for button in self.action_buttons:
                    button.configure(state=tk.NORMAL)
                self.status.set("TAG 검색 실패")
                self._append_log(f"TAG 검색 실패: {value}")
                messagebox.showerror(
                    "TAG 검색 실패",
                    "uwb-tag.local을 찾지 못했습니다. TAG와 PC가 같은 2.4 GHz 네트워크인지 "
                    f"확인하세요.\n\n{value}",
                )
            elif event == "anchor_ota_found" and isinstance(value, tuple):
                role, address = value
                self.running = False
                for button in self.action_buttons:
                    button.configure(state=tk.NORMAL)
                if self.anchor_ota_target_entry is not None:
                    self.anchor_ota_target_entry.delete(0, tk.END)
                    self.anchor_ota_target_entry.insert(0, str(address))
                self.status.set(f"Anchor {role} 검색됨: {address}")
                self._append_log(f"Anchor {role} 검색됨: {address}:3232")
            elif event == "anchor_ota_error":
                self.running = False
                for button in self.action_buttons:
                    button.configure(state=tk.NORMAL)
                self.status.set("Anchor 검색 실패")
                self._append_log(f"Anchor 검색 실패: {value}")
                messagebox.showerror(
                    "Anchor 검색 실패",
                    "선택한 Anchor를 찾지 못했습니다. 최초 OTA 펌웨어를 USB로 설치하고 "
                    f"같은 Wi-Fi에 연결했는지 확인하세요.\n\n{value}",
                )
            elif event == "ota_progress" and isinstance(value, int):
                self.ota_progress.set(value)
                self.status.set(
                    "P4 펌웨어 검증 대기 중..." if value == 100
                    else f"P4 OTA 업로드 중: {value}%"
                )
            elif event == "ota_done":
                self.running = False
                for button in self.action_buttons:
                    button.configure(state=tk.NORMAL)
                if self.ota_target_entry is not None:
                    self.ota_target_entry.configure(state=tk.NORMAL)
                if self.ota_device_box is not None:
                    self.ota_device_box.configure(state="readonly")
                self.status.set("OTA 검증 완료 - P4가 재시작합니다.")
                self._append_log(f"OTA 검증 완료: {value}")
                messagebox.showinfo(
                    "OTA 완료", "펌웨어 검증이 끝났습니다. P4가 재시작합니다."
                )
            elif event == "ota_error":
                self.running = False
                for button in self.action_buttons:
                    button.configure(state=tk.NORMAL)
                if self.ota_target_entry is not None:
                    self.ota_target_entry.configure(state=tk.NORMAL)
                if self.ota_device_box is not None:
                    self.ota_device_box.configure(state="readonly")
                self.status.set("OTA 실패")
                self._append_log(f"OTA 실패: {value}")
                messagebox.showerror("OTA 업로드 실패", str(value))
            elif event == "done":
                code = int(value)
                self.running = False
                for button in self.action_buttons:
                    button.configure(state=tk.NORMAL)
                if code == 0:
                    self.status.set("완료")
                    self._append_log("완료")
                else:
                    self.status.set(f"실패 (종료 코드 {code})")
                    self._append_log(f"실패 (종료 코드 {code})")
                    messagebox.showerror(
                        "작업 실패", f"명령이 종료 코드 {code}(으)로 실패했습니다."
                    )
            elif event == "error":
                self.running = False
                for button in self.action_buttons:
                    button.configure(state=tk.NORMAL)
                self.status.set("실행 실패")
                self._append_log(f"실행 오류: {value}")
                messagebox.showerror("실행 오류", str(value))
        self.root.after(100, self._drain_events)

    def _append_log(self, line: str) -> None:
        self.log.configure(state=tk.NORMAL)
        self.log.insert(tk.END, line + "\n")
        self.log.see(tk.END)
        self.log.configure(state=tk.DISABLED)


def main() -> None:
    root = tk.Tk()
    FirmwareManager(root)
    root.mainloop()


if __name__ == "__main__":
    main()
