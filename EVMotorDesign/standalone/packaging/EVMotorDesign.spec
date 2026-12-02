# PyInstaller spec for the standalone EV motor design tool.
#
# Build with:  pyinstaller packaging/EVMotorDesign.spec --noconfirm
# run from the standalone/ directory. Produces dist/EVMotorDesign(.exe).

import sys
from pathlib import Path

block_cipher = None
ROOT = Path(SPECPATH).parent          # noqa: F821 - SPECPATH is injected

a = Analysis(
    [str(ROOT / "evmotor" / "__main__.py")],
    pathex=[str(ROOT)],
    binaries=[],
    datas=[],
    hiddenimports=[
        "evmotor.gui",
        "matplotlib.backends.backend_tkagg",
        "matplotlib.backends.backend_agg",
    ],
    hookspath=[],
    runtime_hooks=[],
    # Keep the executable small: none of these are used.
    excludes=[
        "pytest", "IPython", "jupyter", "notebook", "pandas", "scipy",
        "PyQt5", "PyQt6", "PySide2", "PySide6", "wx", "sphinx", "setuptools",
        "matplotlib.tests", "numpy.tests",
    ],
    cipher=block_cipher,
    noarchive=False,
)

pyz = PYZ(a.pure, a.zipped_data, cipher=block_cipher)   # noqa: F821

exe = EXE(                                              # noqa: F821
    pyz,
    a.scripts,
    a.binaries,
    a.zipfiles,
    a.datas,
    [],
    name="EVMotorDesign",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    # A GUI app on Windows, but keep the console on other platforms so the
    # CLI output is visible.
    console=(sys.platform != "win32"),
    disable_windowed_traceback=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
    icon=None,
)
