from __future__ import annotations

import threading
import tempfile
import unittest
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from unittest.mock import Mock, patch

import firmware_manager
from firmware_manager import (
    OtaDevice,
    OtaUploadError,
    discover_ota_devices,
    ota_broadcast_addresses,
    parse_ota_target,
    upload_ota_firmware,
)


class CaptureServer(HTTPServer):
    request_path = ""
    content_type = ""
    request_body = b""
    response_status = 200
    response_body = b"Firmware validated."


class CaptureHandler(BaseHTTPRequestHandler):
    def do_POST(self) -> None:
        if not isinstance(self.server, CaptureServer):
            self.send_error(500)
            return
        server = self.server
        content_length = int(self.headers["Content-Length"])
        server.request_path = self.path
        server.content_type = self.headers.get("Content-Type", "")
        server.request_body = self.rfile.read(content_length)
        self.send_response(server.response_status)
        self.end_headers()
        self.wfile.write(server.response_body)


class EarlyRejectHandler(BaseHTTPRequestHandler):
    def do_POST(self) -> None:
        body = b"Waiting for fresh CAN zero-RPM feedback."
        self.send_response(409)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Connection", "close")
        self.end_headers()
        self.wfile.write(body)


class FirmwareManagerOtaTests(unittest.TestCase):
    def test_derives_subnet_broadcasts_from_windows_prefixes(self) -> None:
        with patch("firmware_manager.subprocess.run") as run:
            run.return_value.stdout = (
                '[{"IPAddress":"192.168.0.7","PrefixLength":24},'
                '{"IPAddress":"10.12.1.8","PrefixLength":16},'
                '{"IPAddress":"127.0.0.1","PrefixLength":8}]'
            )
            self.assertEqual(
                ota_broadcast_addresses(),
                ["10.12.255.255", "192.168.0.255", "255.255.255.255"],
            )

    @patch("firmware_manager.ota_broadcast_addresses",
           return_value=["192.168.0.255", "255.255.255.255"])
    def test_discovers_and_deduplicates_hmi_updater_protocol_replies(
        self, _addresses: Mock
    ) -> None:
        with patch("firmware_manager.socket.socket") as socket_factory:
            client = socket_factory.return_value.__enter__.return_value
            client.recvfrom.side_effect = [
                (b"TRACKED_HMI_OTA_V1|1.0", ("192.168.0.23", 42176)),
                (b"TRACKED_HMI_OTA_V1|2.0", ("192.168.0.24", 42176)),
                (b"TRACKED_HMI_OTA_V1|1.0", ("192.168.0.23", 42176)),
                firmware_manager.socket.timeout(),
                firmware_manager.socket.timeout(),
                firmware_manager.socket.timeout(),
            ]
            self.assertEqual(
                discover_ota_devices(),
                [OtaDevice("192.168.0.23", "1.0"), OtaDevice("192.168.0.24", "2.0")],
            )
            self.assertEqual(client.sendto.call_count, 6)
            client.sendto.assert_any_call(
                b"TRACKED_HMI_OTA_DISCOVER_V1", ("192.168.0.255", 42176)
            )
            client.sendto.assert_any_call(
                b"TRACKED_HMI_OTA_DISCOVER_V1", ("255.255.255.255", 42176)
            )

    @patch("firmware_manager.ota_broadcast_addresses",
           return_value=["255.255.255.255"])
    def test_ignores_invalid_discovery_responses(self, _addresses: Mock) -> None:
        with patch("firmware_manager.socket.socket") as socket_factory:
            client = socket_factory.return_value.__enter__.return_value
            client.recvfrom.side_effect = [
                (b"other-device", ("192.168.0.23", 42176)),
                (b"TRACKED_HMI_OTA_V1|1.0", ("192.168.0.23", 1234)),
                (b"TRACKED_HMI_OTA_V1|", ("192.168.0.23", 42176)),
                (b"TRACKED_HMI_OTA_V1|\xff", ("192.168.0.23", 42176)),
                (b"TRACKED_HMI_OTA_V1|" + b"x" * 32, ("192.168.0.23", 42176)),
                firmware_manager.socket.timeout(),
                firmware_manager.socket.timeout(),
                firmware_manager.socket.timeout(),
            ]
            self.assertEqual(discover_ota_devices(), [])

    def test_parses_p4_ip_with_optional_http_port(self) -> None:
        self.assertEqual(parse_ota_target("192.168.1.20"), ("192.168.1.20", 80))
        self.assertEqual(
            parse_ota_target("http://192.168.1.20:8080/"),
            ("192.168.1.20", 8080),
        )

    def test_rejects_non_local_or_ambiguous_targets(self) -> None:
        for target in (
            "",
            "https://192.168.1.20",
            "example.com",
            "192.168.1.20/update",
            "192.168.1.20:70000",
        ):
            with self.subTest(target=target), self.assertRaises(ValueError):
                parse_ota_target(target)

    def test_posts_raw_app_binary_and_reports_upload_progress(self) -> None:
        server = CaptureServer(("127.0.0.1", 0), CaptureHandler)
        thread = threading.Thread(target=server.serve_forever)
        thread.start()
        try:
            with tempfile.TemporaryDirectory() as temporary_directory:
                firmware_path = Path(temporary_directory) / "esp32p4_controller.bin"
                firmware_path.write_bytes(b"sample-p4-app-image")
                progress: list[int] = []
                body = upload_ota_firmware(
                    f"http://127.0.0.1:{server.server_port}",
                    firmware_path,
                    progress.append,
                )
                self.assertEqual(body, "Firmware validated.")
                self.assertEqual(server.request_path, "/update")
                self.assertEqual(server.content_type, "application/octet-stream")
                self.assertEqual(server.request_body, b"sample-p4-app-image")
                self.assertEqual(progress[-1], 100)
        finally:
            server.shutdown()
            thread.join()
            server.server_close()

    def test_surfaces_device_rejection_response(self) -> None:
        server = CaptureServer(("127.0.0.1", 0), CaptureHandler)
        server.response_status = 409
        server.response_body = b"Waiting for fresh CAN zero-RPM feedback."
        thread = threading.Thread(target=server.serve_forever)
        thread.start()
        try:
            with tempfile.TemporaryDirectory() as temporary_directory:
                firmware_path = Path(temporary_directory) / "esp32p4_controller.bin"
                firmware_path.write_bytes(b"sample-p4-app-image")
                with self.assertRaisesRegex(OtaUploadError, "409.*zero-RPM"):
                    upload_ota_firmware(
                        f"127.0.0.1:{server.server_port}", firmware_path
                    )
        finally:
            server.shutdown()
            thread.join()
            server.server_close()

    def test_surfaces_early_rejection_while_upload_is_in_progress(self) -> None:
        server = HTTPServer(("127.0.0.1", 0), EarlyRejectHandler)
        thread = threading.Thread(target=server.serve_forever)
        thread.start()
        try:
            with tempfile.TemporaryDirectory() as temporary_directory:
                firmware_path = Path(temporary_directory) / "esp32p4_controller.bin"
                firmware_path.write_bytes(b"x" * (5 * 1024 * 1024))
                with self.assertRaisesRegex(OtaUploadError, "409.*zero-RPM"):
                    upload_ota_firmware(
                        f"127.0.0.1:{server.server_port}", firmware_path
                    )
        finally:
            server.shutdown()
            thread.join()
            server.server_close()


if __name__ == "__main__":
    unittest.main()
