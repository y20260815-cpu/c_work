# -*- mode: python ; coding: utf-8 -*-


a = Analysis(
    ['C:/Users/admin/SynologyDrive/6k2jvr_work/prj_ESPN32/esp32_interface_rc_lift/tools/ota_update.py'],
    pathex=[],
    binaries=[],
    datas=[('C:/Users/admin/SynologyDrive/6k2jvr_work/prj_ESPN32/esp32_interface_rc_lift/flash_bins/firmware.bin', '.')],
    hiddenimports=[],
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[],
    noarchive=False,
    optimize=0,
)
pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name='ota_update_progress',
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,
    upx_exclude=[],
    runtime_tmpdir=None,
    console=False,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
)
