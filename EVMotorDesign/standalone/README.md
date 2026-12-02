# EVMotorDesign — standalone edition (no MATLAB)

A pure-Python port of the MATLAB toolbox in `../src`, packaged as a single
executable. It needs **no MATLAB, no MATLAB Runtime and no Python** on the
machine that runs it.

## Get the executable

**Download a prebuilt one.** Every push to this repository builds
`EVMotorDesign.exe` (Windows) plus Linux and macOS binaries in GitHub Actions.
Open the latest run under the repository's **Actions → Build standalone
executables** tab and download the artifact for your platform. Tagged releases
(`v*`) also get the binaries attached.

**Or build it yourself** — one command, a few minutes:

```bat
REM Windows
cd EVMotorDesign\standalone
packaging\build.bat
REM -> dist\EVMotorDesign.exe
```

```bash
# Linux / macOS
cd EVMotorDesign/standalone
./packaging/build.sh
# -> dist/EVMotorDesign
```

The build script installs the dependencies, runs the test suite, builds the
executable and smoke-tests it. You need Python 3.9+ to *build*; the result
does not.

## Use it

Double-click the executable for the graphical interface: vehicle
specification on the left, the characteristic plots in tabs, with buttons to
save the report and the figures.

It is also a command-line tool:

```bash
EVMotorDesign                                   # GUI
EVMotorDesign --no-gui                          # report for the default vehicle
EVMotorDesign --no-gui -p citycar --cycles      # a 46 kW design + drive cycles
EVMotorDesign --no-gui -p escooter --figures out/ --report out/report.txt
EVMotorDesign --no-gui --type SynRM --cooling water --vdc 400
EVMotorDesign --no-gui -p citycar --mass 1400 --vmax 150 --grade 25
EVMotorDesign --help
```

Any vehicle parameter can be overridden on top of a preset: `--mass`, `--cd`,
`--af`, `--crr`, `--rw`, `--gear`, `--eta-dl`, `--vmax`, `--grade`,
`--vgrade`, `--vacc`, `--tacc`.

## What it computes

Exactly what the MATLAB toolbox does — requirements from the four duty points,
electromagnetic sizing with the winding search and volume-correction loop, the
torque–speed envelope under the current and voltage limits, the
loss-minimising efficiency map, drive-cycle consumption and duty, the design
report with its pass/fail checks, and all eight characteristic plots. See
`../docs/EV_Motor_Requirements.md` for the method and its limits.

The one thing it does not do is build the Simulink model, which needs MATLAB.

## Layout

| Path | Purpose |
|---|---|
| `evmotor/vehicle.py` | vehicle presets and the specification dataclass |
| `evmotor/requirements.py` | vehicle dynamics → the four duty points |
| `evmotor/machine.py` | sizing, winding search, circuit parameters |
| `evmotor/envelope.py` | MTPA / flux-weakening solvers and the envelope |
| `evmotor/effmap.py` | loss-minimising efficiency map |
| `evmotor/drivecycle.py` | consumption and thermal duty |
| `evmotor/report.py` | the text design report |
| `evmotor/plots.py` | the eight characteristic panels |
| `evmotor/gui.py` | tkinter + matplotlib application |
| `evmotor/cli.py` | command-line interface |
| `tests/test_engine.py` | physics-invariant and regression tests |
| `packaging/` | PyInstaller spec, build scripts, GUI smoke test |

## Tests

```bash
cd EVMotorDesign/standalone
python -m unittest discover -s tests -t . -v
```

25 tests covering hand-computed duty points, solver optimality against brute
force (MTPA is the true maximum on the current circle; the envelope point is
the true constrained maximum), both limits respected exactly, loss bookkeeping,
drive-cycle bounds, and regression locks on the four reference designs.

## Relationship to the MATLAB toolbox

The port follows the MATLAB source function by function and reproduces its
reference designs. Both are maintained together; if you change the physics in
one, change it in the other and update the regression values in
`tests/test_engine.py`.

If you *do* have MATLAB and would rather compile the original toolbox, use
`../packaging_matlab/build_standalone.m`. That route needs MATLAB and MATLAB
Compiler once, and the free MATLAB Runtime (several GB) on every machine that
runs the result — which is why the Python edition is the better default.
