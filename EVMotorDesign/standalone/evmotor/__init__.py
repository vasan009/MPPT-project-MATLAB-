"""EV traction motor design toolbox (1 kW - 50 kW), standalone edition.

A pure-Python port of the MATLAB toolbox in EVMotorDesign/src, so the design
and analysis run without MATLAB. The numerical results match the MATLAB
implementation; see standalone/tests/test_parity.py.
"""
from .vehicle import Vehicle, PRESETS, preset
from .requirements import Requirements, DutyPoint, requirements
from .machine import Machine, Options, size_motor, parameters
from .envelope import Envelope, envelope, max_torque_at_speed, mtpa_current
from .effmap import EfficiencyMap, efficiency_map, sample_eta
from .drivecycle import CycleResult, drive_cycle, CYCLES
from .report import design_report

__version__ = "1.0.0"

__all__ = [
    "Vehicle", "PRESETS", "preset",
    "Requirements", "DutyPoint", "requirements",
    "Machine", "Options", "size_motor", "parameters",
    "Envelope", "envelope", "max_torque_at_speed", "mtpa_current",
    "EfficiencyMap", "efficiency_map", "sample_eta",
    "CycleResult", "drive_cycle", "CYCLES",
    "design_report", "__version__",
]
