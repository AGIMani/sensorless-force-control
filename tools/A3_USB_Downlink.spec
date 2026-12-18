# -*- mode: python ; coding: utf-8 -*-

from pathlib import Path
import os
fast_launch = os.environ.get('A3_FAST_LAUNCH') == '1'
source_root = Path(SPECPATH).parent / 'src'

a = Analysis(
    [str(source_root / 'A3_USB_Downlink.pyw')],
    pathex=[str(source_root)],
    binaries=[],
    datas=[(str(source_root / 'H7_USB_OTA.pyw'), '.'), (str(source_root / 'A3_Data_Viewer.html'), '.'), (str(source_root / 'assets/A3.2_0908-2011.urdf'), 'assets'), (str(source_root / 'assets/daxian_logo.png'), 'assets'), (str(source_root / 'assets/daxian_header.png'), 'assets'), (str(source_root / 'gravity_model.json'), '.'), (str(source_root / 'gravity_config.json'), '.'), (str(source_root / 'assets/collision_thresholds.json'), 'assets'), (str(source_root / 'assets/current_monitor_view.html'), 'assets')],
    hiddenimports=['serial.tools.list_ports', 'serial.tools.list_ports_windows', 'a3_gravity_model'],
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
    *([] if fast_launch else [a.binaries, a.datas]),
    [],
    exclude_binaries=fast_launch,
    contents_directory='_collision_runtime' if fast_launch else '_internal',
    name='A3_Collision' if fast_launch else 'A3_USB_Downlink',
    icon=str(source_root / 'assets/daxian_logo.png'),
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
if fast_launch:
    COLLECT(exe, a.binaries, a.datas, strip=False, upx=False, name='A3_Collision')
