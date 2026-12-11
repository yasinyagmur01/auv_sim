"""Otonomi yığını: kestirim, kontrol, dağıtım, güdüm, görev.

Bu paket **kapalı döngünün karar tarafıdır** ve gerçek durumu görmez
(SIM_SPEC_2 1.2, T16). Fizik tarafı `uwsim.physics` ve `uwsim.core`tadır.
"""

from uwsim.autonomy.allocation import (
    AllocationResult,
    ThrusterLimits,
    achievable_set_report,
    allocate,
    pwm_from_thrust,
)
from uwsim.autonomy.base import (
    BusProbe,
    ConstantCommand,
    RecordingAutonomy,
    ScriptedCommand,
)
from uwsim.autonomy.control import (
    ControllerConfig,
    ControlReference,
    Pid,
    PidGains,
    StateEstimate,
    VehicleController,
    feedforward_vertical,
    tilt_from_euler,
)
from uwsim.autonomy.estimator import DirectEstimator
from uwsim.autonomy.stack import ControlAutonomy, FixedReference, ScheduledReference

__all__ = [
    "AllocationResult",
    "BusProbe",
    "ConstantCommand",
    "ControlAutonomy",
    "ControlReference",
    "ControllerConfig",
    "DirectEstimator",
    "FixedReference",
    "Pid",
    "PidGains",
    "RecordingAutonomy",
    "ScheduledReference",
    "ScriptedCommand",
    "StateEstimate",
    "ThrusterLimits",
    "VehicleController",
    "achievable_set_report",
    "allocate",
    "feedforward_vertical",
    "pwm_from_thrust",
    "tilt_from_euler",
]
