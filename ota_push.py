"""Minimal ArduinoOTA pusher using a pre-computed password HASH directly
(instead of espota.py's MD5(plaintext)), since only the hash is known here.
Usage: python ota_push.py <esp_ip> <firmware.bin> <password_hash>
"""
import hashlib
import os
import socket
import sys
import time

FLASH = 0
AUTH = 200
TIMEOUT = 2


def main():
    esp_ip, filename, password_hash = sys.argv[1], sys.argv[2], sys.argv[3]
    esp_port = 3232
    host_port = 48266

    content_size = os.path.getsize(filename)
    with open(filename, "rb") as f:
        content = f.read()
    file_md5 = hashlib.md5(content).hexdigest()
    print(f"size={content_size} md5={file_md5}")

    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", host_port))
    sock.listen(1)

    message = f"{FLASH} {host_port} {content_size} {file_md5}\n"

    sock2 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    remote = (esp_ip, esp_port)
    data = None
    for attempt in range(10):
        sock2.sendto(message.encode(), remote)
        sock2.settimeout(TIMEOUT)
        try:
            data = sock2.recv(64).decode()
            break
        except socket.timeout:
            print(f"invite attempt {attempt+1} timed out")
    if data is None:
        print("No response from ESP")
        return 1
    print(f"invite reply: {data!r}")

    if data != "OK":
        if data.startswith("AUTH"):
            nonce = data.split()[1]
            cnonce_text = f"{filename}{content_size}{file_md5}{esp_ip}"
            cnonce = hashlib.md5(cnonce_text.encode()).hexdigest()
            passmd5 = password_hash
            result_text = f"{passmd5}:{nonce}:{cnonce}"
            result = hashlib.md5(result_text.encode()).hexdigest()
            auth_msg = f"{AUTH} {cnonce} {result}\n"
            sock2.sendto(auth_msg.encode(), remote)
            sock2.settimeout(10)
            try:
                data = sock2.recv(32).decode()
            except socket.timeout:
                print("No answer to authentication")
                return 1
            print(f"auth reply: {data!r}")
            if data != "OK":
                print("Auth failed")
                return 1
        else:
            print(f"Bad answer: {data}")
            return 1
    sock2.close()

    print("Waiting for device to connect back...")
    sock.settimeout(15)
    try:
        connection, _addr = sock.accept()
    except socket.timeout:
        print("No response from device")
        return 1
    connection.settimeout(None)

    offset = 0
    last_ok = False
    while offset < content_size:
        chunk = content[offset:offset + 1024]
        offset += len(chunk)
        connection.settimeout(10)
        connection.sendall(chunk)
        res = connection.recv(10).decode(errors="ignore")
        last_ok = "OK" in res
        print(f"\rsent {offset}/{content_size} resp={res!r}", end="")
    print()

    if last_ok:
        print("Upload complete (OK on last chunk)")
        connection.close()
        sock.close()
        return 0

    print("Waiting for final result...")
    try:
        while True:
            connection.settimeout(60)
            data = connection.recv(32).decode(errors="ignore")
            print(f"result: {data!r}")
            if "OK" in data:
                connection.close()
                sock.close()
                return 0
    except socket.timeout:
        print("Timed out waiting for result")
        return 1


if __name__ == "__main__":
    sys.exit(main())
