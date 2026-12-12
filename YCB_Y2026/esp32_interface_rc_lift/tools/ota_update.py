"""Standalone ESP32 ArduinoOTA firmware uploader.

Pack with PyInstaller and flash_bins/firmware.bin as bundled data.
"""

from __future__ import annotations

import hashlib
import os
import random
import shutil
import socket
import subprocess
import sys
import threading
import tkinter as tk
from tkinter import messagebox, ttk
from pathlib import Path
from typing import Callable


ESP_OTA_PORT = 3232
INVITE_TIMEOUT_SECONDS = 2
UPLOAD_TIMEOUT_SECONDS = 20
CHUNK_SIZE = 1024


def bundled_firmware_path() -> Path:
    bundle_root = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent))
    candidates = (
        bundle_root / "firmware.bin",
        bundle_root / "flash_bins" / "firmware.bin",
        Path(__file__).resolve().parents[1] / "flash_bins" / "firmware.bin",
    )
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    raise FileNotFoundError("EXE에 포함된 firmware.bin을 찾을 수 없습니다.")


def project_root() -> Path:
    candidates = [
        Path.cwd(),
        Path(sys.executable).resolve().parent,
        Path(sys.executable).resolve().parent.parent,
        Path(__file__).resolve().parent.parent,
    ]
    for candidate in candidates:
        if (candidate / "platformio.ini").is_file():
            return candidate
    raise FileNotFoundError(
        "platformio.ini를 찾을 수 없습니다. 빌드 기능은 EXE를 프로젝트의 dist 폴더에서 실행하십시오."
    )


def platformio_command() -> str:
    for name in ("pio", "platformio"):
        found = shutil.which(name)
        if found:
            return found
    user_profile = Path(os.environ.get("USERPROFILE", ""))
    for name in ("pio.exe", "platformio.exe"):
        candidate = user_profile / ".platformio" / "penv" / "Scripts" / name
        if candidate.is_file():
            return str(candidate)
    raise FileNotFoundError("PlatformIO를 찾을 수 없습니다. PlatformIO Core를 설치하십시오.")


def upload_firmware(
    target_ip: str,
    firmware: Path,
    progress_callback: Callable[[int], None] | None = None,
) -> None:
    image = firmware.read_bytes()
    image_size = len(image)
    image_md5 = hashlib.md5(image).hexdigest()

    tcp_server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    tcp_server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    tcp_server.bind(("0.0.0.0", random.randint(10000, 60000)))
    tcp_server.listen(1)
    local_port = tcp_server.getsockname()[1]

    invitation = f"0 {local_port} {image_size} {image_md5}\n".encode("ascii")
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.settimeout(INVITE_TIMEOUT_SECONDS)

    print(f"대상 장치 : {target_ip}:{ESP_OTA_PORT}")
    print(f"펌웨어    : {image_size:,} bytes, MD5 {image_md5}")
    print("OTA 연결 요청 중", end="", flush=True)

    response = b""
    try:
        for _ in range(10):
            udp.sendto(invitation, (target_ip, ESP_OTA_PORT))
            try:
                response, _ = udp.recvfrom(64)
                break
            except socket.timeout:
                print(".", end="", flush=True)
        print()
    finally:
        udp.close()

    if response.strip() != b"OK":
        tcp_server.close()
        detail = response.decode("utf-8", errors="replace").strip() or "응답 없음"
        raise RuntimeError(f"장치가 OTA 요청을 수락하지 않았습니다: {detail}")

    tcp_server.settimeout(UPLOAD_TIMEOUT_SECONDS)
    try:
        connection, address = tcp_server.accept()
    except socket.timeout as exc:
        tcp_server.close()
        raise RuntimeError("장치의 펌웨어 전송 연결 시간이 초과되었습니다.") from exc

    print(f"장치 연결됨: {address[0]}:{address[1]}")
    sent = 0
    last_percent = -1
    last_response = b""
    try:
        connection.settimeout(UPLOAD_TIMEOUT_SECONDS)
        for offset in range(0, image_size, CHUNK_SIZE):
            chunk = image[offset : offset + CHUNK_SIZE]
            connection.sendall(chunk)
            last_response = connection.recv(32)
            sent += len(chunk)
            percent = sent * 100 // image_size
            if percent != last_percent:
                if progress_callback:
                    progress_callback(percent)
                last_percent = percent
        print("펌웨어 전송 완료: 100%")

        if b"OK" not in last_response:
            connection.settimeout(60)
            result = connection.recv(64)
            if b"OK" not in result:
                detail = result.decode("utf-8", errors="replace").strip()
                raise RuntimeError(f"장치가 업데이트 완료를 확인하지 않았습니다: {detail}")
    finally:
        connection.close()
        tcp_server.close()


class OtaUpdateApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("ESP32 OTA Firmware Updater")
        self.root.geometry("620x420")
        self.root.minsize(540, 360)

        outer = ttk.Frame(root, padding=16)
        outer.pack(fill="both", expand=True)

        ttk.Label(outer, text="ESP32 OTA 펌웨어 업데이트",
                  font=("Malgun Gothic", 16, "bold")).pack(anchor="w")
        ttk.Label(outer, text="PC와 ESP32가 같은 네트워크에 연결되어 있어야 합니다.").pack(
            anchor="w", pady=(4, 14)
        )

        ip_row = ttk.Frame(outer)
        ip_row.pack(fill="x")
        ttk.Label(ip_row, text="장치 IP:").pack(side="left")
        self.ip_var = tk.StringVar(value="192.168.0.111")
        self.ip_entry = ttk.Entry(ip_row, textvariable=self.ip_var, width=22)
        self.ip_entry.pack(side="left", padx=(8, 12))
        self.build_button = ttk.Button(ip_row, text="빌드", command=self.start_build)
        self.build_button.pack(side="left", padx=(0, 6))
        self.flash_button = ttk.Button(ip_row, text="플래시", command=self.start_flash)
        self.flash_button.pack(side="left", padx=(0, 6))
        self.build_update_button = ttk.Button(
            ip_row, text="빌드 + 업데이트", command=self.start_build_update
        )
        self.build_update_button.pack(side="left")
        self.action_buttons = (
            self.build_button,
            self.flash_button,
            self.build_update_button,
        )

        self.status_var = tk.StringVar(value="대기 중")
        ttk.Label(outer, textvariable=self.status_var).pack(anchor="w", pady=(14, 5))
        self.progress = ttk.Progressbar(outer, mode="determinate", maximum=100, value=0)
        self.progress.pack(fill="x")

        self.log = tk.Text(outer, height=14, wrap="word", state="disabled",
                           font=("Consolas", 9))
        self.log.pack(fill="both", expand=True, pady=(12, 0))

    def append_log(self, text: str) -> None:
        self.root.after(0, self._append_log, text)

    def _append_log(self, text: str) -> None:
        self.log.configure(state="normal")
        if "\r" in text:
            text = text.replace("\r", "")
        self.log.insert("end", text)
        self.log.see("end")
        self.log.configure(state="disabled")

    def validate_ip(self) -> str | None:
        target_ip = self.ip_var.get().strip()
        try:
            socket.inet_aton(target_ip)
        except OSError:
            messagebox.showerror("입력 오류", "올바른 IPv4 주소를 입력하십시오.")
            return None
        return target_ip

    def set_busy(self, busy: bool) -> None:
        state = "disabled" if busy else "normal"
        for button in self.action_buttons:
            button.configure(state=state)
        self.ip_entry.configure(state=state)

    def start_build(self) -> None:
        self.set_busy(True)
        self.status_var.set("펌웨어 빌드 중...")
        self.progress.configure(mode="indeterminate", value=0)
        self.progress.start(12)
        self._append_log("\n=== 펌웨어 빌드 시작 ===\n")
        threading.Thread(target=self._build_worker, args=(False,), daemon=True).start()

    def start_flash(self) -> None:
        target_ip = self.validate_ip()
        if not target_ip:
            return
        self._start_upload(target_ip, bundled_firmware_path())

    def start_build_update(self) -> None:
        target_ip = self.validate_ip()
        if not target_ip:
            return
        self.set_busy(True)
        self.status_var.set("펌웨어 빌드 중...")
        self.progress.configure(mode="indeterminate", value=0)
        self.progress.start(12)
        self._append_log("\n=== 빌드 + OTA 업데이트 시작 ===\n")
        threading.Thread(
            target=self._build_worker, args=(True, target_ip), daemon=True
        ).start()

    def _start_upload(self, target_ip: str, firmware: Path) -> None:
        self.set_busy(True)
        self.status_var.set("업데이트 진행 중...")
        self.progress.stop()
        self.progress.configure(mode="determinate", maximum=100, value=0)
        self._append_log(f"\n=== OTA 시작: {target_ip} ===\n")
        threading.Thread(
            target=self._upload_worker, args=(target_ip, firmware), daemon=True
        ).start()

    def _build_firmware(self) -> Path:
        root = project_root()
        command = [platformio_command(), "run", "-e", "esp32dev-ota"]
        print(f"프로젝트  : {root}")
        print(f"빌드 명령 : {' '.join(command)}")
        creation_flags = subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0
        process = subprocess.Popen(
            command,
            cwd=root,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            creationflags=creation_flags,
        )
        assert process.stdout is not None
        for line in process.stdout:
            print(line, end="")
        result = process.wait()
        if result != 0:
            raise RuntimeError(f"PlatformIO 빌드 실패 (종료 코드 {result})")
        firmware = root / ".pio" / "build" / "esp32dev-ota" / "firmware.bin"
        if not firmware.is_file():
            raise FileNotFoundError(f"빌드된 펌웨어를 찾을 수 없습니다: {firmware}")
        print(f"[성공] 펌웨어 빌드 완료: {firmware}")
        return firmware

    def _build_worker(self, update_after_build: bool, target_ip: str = "") -> None:
        try:
            firmware = self._build_firmware()
            if update_after_build:
                self.root.after(0, self._start_upload, target_ip, firmware)
            else:
                self.root.after(0, self._finish, True, "펌웨어 빌드가 완료되었습니다.")
        except Exception as exc:
            self.append_log(f"\n[실패] {exc}\n")
            self.root.after(0, self._finish, False, str(exc))

    def _upload_worker(self, target_ip: str, firmware: Path) -> None:
        try:
            upload_firmware(target_ip, firmware, self.update_progress)
            self.append_log("\n[성공] OTA 업데이트가 완료되었습니다.\n")
            self.root.after(0, self._finish, True, "OTA 업데이트가 완료되었습니다.\n장치가 재부팅됩니다.")
        except Exception as exc:
            self.append_log(f"\n[실패] {exc}\n")
            self.root.after(0, self._finish, False, str(exc))

    def _finish(self, success: bool, message: str) -> None:
        self.progress.stop()
        if success:
            self.progress.configure(mode="determinate", maximum=100)
            self.progress.configure(value=100)
        self.status_var.set("완료" if success else "실패")
        self.set_busy(False)
        if success:
            messagebox.showinfo("업데이트 완료", message)
        else:
            messagebox.showerror("업데이트 실패", message)

    def update_progress(self, percent: int) -> None:
        self.root.after(0, self._update_progress, percent)

    def _update_progress(self, percent: int) -> None:
        self.progress.configure(value=percent)
        self.status_var.set(f"펌웨어 전송 중... {percent}%")


class GuiWriter:
    def __init__(self, app: OtaUpdateApp) -> None:
        self.app = app

    def write(self, text: str) -> int:
        if text:
            self.app.append_log(text)
        return len(text)

    def flush(self) -> None:
        pass


def main() -> int:
    root = tk.Tk()
    app = OtaUpdateApp(root)
    writer = GuiWriter(app)
    sys.stdout = writer
    sys.stderr = writer
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
