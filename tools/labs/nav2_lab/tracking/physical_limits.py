"""Backward-compatible import path for shared SCROBOT wheel limits."""
from pathlib import Path
import sys

_LABS=Path(__file__).resolve().parents[2]
if str(_LABS) not in sys.path:
    sys.path.insert(0,str(_LABS))

from shared.drive_limits import (
    WHEEL_RADIUS_M,WHEEL_DIAMETER_M,WHEEL_SEPARATION,
    WHEEL_MAX_RPM,WHEEL_FULL_SPEED_TIME_S,WHEEL_MAX_RPM_PER_S,
    RPM_WHEEL_MAX_MPS,MAX_WHEEL_MPS,MAX_WHEEL_ACCEL_MPS2,
    MAX_LINEAR_MPS,MAX_ANGULAR_RADPS,MAX_LINEAR_ACCEL_MPS2,
    MAX_ANGULAR_ACCEL_RADPS2,RATED_WHEEL_MAX_MPS,
    wheel_geometry,wheel_speeds,chassis_speeds,speed_envelope,
    WheelCommandLimiter,capabilities,
)

__all__=[
    "WHEEL_RADIUS_M","WHEEL_DIAMETER_M","WHEEL_SEPARATION",
    "WHEEL_MAX_RPM","WHEEL_FULL_SPEED_TIME_S","WHEEL_MAX_RPM_PER_S",
    "RPM_WHEEL_MAX_MPS","MAX_WHEEL_MPS","MAX_WHEEL_ACCEL_MPS2",
    "MAX_LINEAR_MPS","MAX_ANGULAR_RADPS","MAX_LINEAR_ACCEL_MPS2",
    "MAX_ANGULAR_ACCEL_RADPS2","RATED_WHEEL_MAX_MPS",
    "wheel_geometry","wheel_speeds","chassis_speeds","speed_envelope",
    "WheelCommandLimiter","capabilities",
]
