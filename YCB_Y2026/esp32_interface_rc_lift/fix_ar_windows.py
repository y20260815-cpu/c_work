# fix_ar_windows.py
# 1) Windows ar.exe "unable to rename .a; reason: File exists" 오류 방지
#    SCons 빌드 병렬도를 1로 강제 -> ar.exe 경쟁 조건 제거
# 2) config.ini -> 컴파일러 -D 플래그로 직접 주입 (config.h 불필요)
Import("env")
import SCons.Script
import configparser, os

env.SetOption("num_jobs", 1)
SCons.Script.SetOption('num_jobs', 1)

# -- config.ini -> CPPDEFINES 주입 -----------------------------------------
script_dir = env.subst("$PROJECT_DIR")
ini_path   = os.path.join(script_dir, "config.ini")

parser = configparser.ConfigParser(inline_comment_prefixes=(';', '#'))
parser.read([ini_path, os.path.join(script_dir, "config.local.ini")], encoding='utf-8-sig')

ssid     = parser.get("wifi",     "ssid",           fallback="").strip('"')
password = parser.get("wifi",     "password",       fallback="").strip('"')
kb_lr    = int(parser.get("settings", "kb_left_right", fallback="0").strip())
ota_ip      = parser.get("ota", "ip",       fallback="").strip()
ota_host    = parser.get("ota", "host_ip",  fallback="").strip()
ota_gateway = parser.get("ota", "gateway",  fallback="192.168.0.1").strip()

env.Append(CPPDEFINES=[
    ('WIFI_SSID',       '\\"' + ssid + '\\"'),
    ('WIFI_PASSWORD',   '\\"' + password + '\\"'),
    ('KB_LEFT_RIGHT',   str(kb_lr)),
    ('WIFI_STATIC_IP',  '\\"' + ota_ip + '\\"'),
    ('WIFI_GATEWAY',    '\\"' + ota_gateway + '\\"'),
])

# esp32dev-ota 환경일 때 upload_port와 host_ip를 config.ini에서 자동 설정
if env.get("PIOENV") == "esp32dev-ota":
    if ota_ip:
        env.Replace(UPLOAD_PORT=ota_ip)
        print("[config] UPLOAD_PORT={}".format(ota_ip))
    if ota_host:
        flags = env.get("UPLOAD_FLAGS", [])
        # --host_ip 중복 방지
        flags = [f for f in flags if not str(f).startswith("--host_ip")]
        flags.append("--host_ip={}".format(ota_host))
        env.Replace(UPLOAD_FLAGS=flags)
        print("[config] UPLOAD_FLAGS host_ip={}".format(ota_host))

print("[config] WIFI_SSID={}, KB_LEFT_RIGHT={}".format(ssid, kb_lr))
