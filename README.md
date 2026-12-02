# MPPT project (MATLAB)

This repository hosts MATLAB/Simulink work for power-electronics and drive
projects.

## EV traction motor design toolbox (1 kW – 50 kW)

`EVMotorDesign/` is a self-contained MATLAB toolbox that takes an electric
vehicle specification, derives the traction requirements, sizes a machine
anywhere in the 1 kW – 50 kW band, shows the full characteristic set for EV duty,
and builds a Simulink model of the complete drive.

### Run it without MATLAB

`EVMotorDesign/standalone/` is a pure-Python port of the toolbox packaged as a
single executable — **no MATLAB, no MATLAB Runtime, no Python** needed to run
it. Download `EVMotorDesign.exe` (or the Linux/macOS binary) from the latest
**Actions → Build standalone executables** run, or build it in one command:

```bat
cd EVMotorDesign\standalone
packaging\build.bat          REM Windows  -> dist\EVMotorDesign.exe
```
```bash
cd EVMotorDesign/standalone
./packaging/build.sh         # Linux/macOS -> dist/EVMotorDesign
```

Double-click for the GUI, or drive it from the command line:

```bash
EVMotorDesign --no-gui -p citycar --cycles --figures out/
```

It reproduces the MATLAB results exactly; the only thing it cannot do is build
the Simulink model. See `EVMotorDesign/standalone/README.md`. If you do have
MATLAB and want to compile the original toolbox instead, use
`EVMotorDesign/packaging_matlab/build_standalone.m` (needs MATLAB Compiler to
build and the free MATLAB Runtime to run).

### Quick start (in MATLAB)

```matlab
addpath(genpath('EVMotorDesign'));
evAddPaths();

EVMotorDesignApp            % interactive app
% or, from the command line:
run_EVMotorDesign_demo      % sizes, reports and plots everything
```

### What it produces

- **Requirements** from vehicle dynamics: top speed, gradeability, grade start
  and acceleration, reduced to peak/continuous torque, power, corner speed and
  CPSR.
- **A sized machine**: main dimensions, pole and slot count, winding (turns,
  parallel paths, slot and tooth geometry), `λ_m`, `Rs`, `Ld`, `Lq`, inertia,
  masses and material split, inverter kVA.
- **Every EV-relevant characteristic**: torque–speed and power–speed envelope
  with MTPA / flux-weakening / MTPV regions, efficiency map, loss breakdown,
  dq-plane current trajectory against the current-limit circle and voltage
  ellipses, torque-versus-current split into PM and reluctance components,
  voltage headroom, power factor, road-load match, and drive-cycle duty.
- **A Simulink drive model** built programmatically: speed and current control,
  MTPA/flux-weakening allocation, average-value inverter, dq machine, vehicle
  road load.

### Files

| Path | Purpose |
|---|---|
| `src/evVehicleRequirements.m` | vehicle dynamics → traction requirements |
| `src/evVehiclePreset.m`, `evDefaultVehicle.m` | vehicle classes (scooter → city car) |
| `src/evMotorSizing.m` | electromagnetic sizing and winding search |
| `src/evPMSMParameters.m` | geometry → `λ_m`, `Rs`, `Ld`, `Lq`, masses, losses |
| `src/evOperatingEnvelope.m` | torque–speed capability under current + voltage limits |
| `src/evMaxTorqueAtSpeed.m`, `evIqVoltageLimit.m`, `evMTPA.m` | shared solvers |
| `src/evEfficiencyMap.m` | loss-minimising efficiency map |
| `src/evDriveCycle.m` | consumption and thermal duty over drive cycles |
| `src/evPlotCharacteristics.m` | the full characteristic figure |
| `src/evDesignReport.m` | text requirements + design report with checks |
| `src/evBuildSimulinkModel.m`, `evSimParams.m` | Simulink model and its parameters |
| `app/EVMotorDesignApp.m` | interactive app (programmatic, no `.mlapp` binary) |
| `examples/` | demo and machine-type trade study |
| `docs/` | requirements rationale, method, and limitations |
| `standalone/` | Python port + packaged executable (runs without MATLAB) |
| `packaging_matlab/build_standalone.m` | MATLAB Compiler build (needs MATLAB) |

### Requirements

To run the executable: nothing at all. To run the MATLAB toolbox:
MATLAB R2021a or later. The analysis, plots and app need base MATLAB only;
`evBuildSimulinkModel` additionally needs Simulink (but not Simscape or Motor
Control Blockset).

### Scope

`docs/EV_Motor_Requirements.md` states the method and, importantly, its limits:
fundamental-wave magnetic circuit, linear iron, constant `Ld`/`Lq`, Steinmetz
core loss, no thermal network. It is a first pass to set main dimensions and
seed an FEA study — not a sign-off tool.
