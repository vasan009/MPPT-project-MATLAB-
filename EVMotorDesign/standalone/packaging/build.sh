#!/usr/bin/env bash
# Build the standalone executable on Linux or macOS.
#
#   cd EVMotorDesign/standalone && ./packaging/build.sh
#
# The result is dist/EVMotorDesign, which runs with no Python and no MATLAB.
set -euo pipefail

cd "$(dirname "$0")/.."
PY="${PYTHON:-python3}"

echo "==> Installing build dependencies"
"$PY" -m pip install --upgrade pip
"$PY" -m pip install -r requirements.txt pyinstaller

echo "==> Running the test suite"
"$PY" -m unittest discover -s tests -t . -v

echo "==> Building the executable"
"$PY" -m PyInstaller packaging/EVMotorDesign.spec --noconfirm --clean

echo "==> Smoke-testing the executable"
./dist/EVMotorDesign --version
./dist/EVMotorDesign --no-gui -p escooter | head -5

echo
echo "Built: $(pwd)/dist/EVMotorDesign"
