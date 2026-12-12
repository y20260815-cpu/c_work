import os
import shutil
import subprocess
import sys

Import("env")

def copy_bins_to_flash_bins(source, target, env):
    project_dir = env.subst("$PROJECT_DIR")
    build_dir = env.subst("$BUILD_DIR")
    dest_dir = os.path.join(project_dir, "flash_bins")
    os.makedirs(dest_dir, exist_ok=True)

    # 빌드 결과 .bin 복사
    for name in ["firmware.bin", "bootloader.bin", "partitions.bin"]:
        src = os.path.join(build_dir, name)
        if os.path.exists(src):
            shutil.copy2(src, os.path.join(dest_dir, name))
            print(f"[copy_bins] {name} -> flash_bins/")

    # boot_app0.bin: 프레임워크 패키지에서 복사
    framework_dir = env.subst("$FRAMEWORK_DIR")
    boot_app0 = os.path.join(framework_dir, "tools", "partitions", "boot_app0.bin")
    if os.path.exists(boot_app0):
        shutil.copy2(boot_app0, os.path.join(dest_dir, "boot_app0.bin"))
        print("[copy_bins] boot_app0.bin -> flash_bins/")

    # as_nvs_default.bin: as_nvs_default.csv 로부터 자동 생성
    csv_path = os.path.join(dest_dir, "as_nvs_default.csv")
    bin_path = os.path.join(dest_dir, "as_nvs_default.bin")
    if os.path.exists(csv_path):
        try:
            result = subprocess.run(
                [sys.executable, "-m", "esp_idf_nvs_partition_gen",
                 "generate", csv_path, bin_path, "0x5000"],
                capture_output=True, text=True
            )
            if result.returncode == 0:
                print("[copy_bins] as_nvs_default.bin 생성 완료")
            else:
                print(f"[copy_bins] as_nvs_default.bin 생성 실패: {result.stderr.strip()}")
        except Exception as e:
            print(f"[copy_bins] as_nvs_default.bin 생성 오류: {e}")
    else:
        print(f"[copy_bins] {csv_path} 없음 → as_nvs_default.bin 생성 건너땀")

    print("[copy_bins] 완료: flash_bins/ 폴더 업데이트됨")

env.AddPostAction("$BUILD_DIR/firmware.bin", copy_bins_to_flash_bins)
