#!/usr/bin/env/python3
# File name   : Move.py
# Website     : www.Adeept.com
# Author      : Adeept
# Date        : 2025/04/16
import time
import math
import threading
import RPIservo
import gyro
import sys
import os
import json

# Optional IMU import
try:
    import adafruit_mpu6050
    import Kalman_Filter as Kalman_filter
    import PID
    MPU6050_AVAILABLE = True
except ImportError:
    MPU6050_AVAILABLE = False
    print("⚠️  MPU6050 not available - IMU features disabled")

# New imports for CircuitPython
from adafruit_pca9685 import PCA9685
import board
import busio

# Add parent directory to path to import protocol module
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from protocol import *

# ==================== Action Control Lock ====================
# Flag to prevent GUI movement commands when Actions are executing
action_in_progress = False
action_lock = threading.Lock()

def set_action_in_progress(in_progress: bool):
    """
    Set the action in progress flag.
    When True, GUI movement commands should be ignored to prevent servo conflicts.
    """
    global action_in_progress
    with action_lock:
        action_in_progress = in_progress
        if in_progress:
            print("[Move] ⚠️  ROS2 Action active - GUI movement commands suspended")
        else:
            print("[Move] ✓ ROS2 Action completed - GUI movement commands restored")

def is_action_in_progress() -> bool:
    """Check if an action is currently executing."""
    with action_lock:
        return action_in_progress


def _pulse_to_duty_cycle(pulse):
    """Converts a 12-bit pulse width (0-4095) to a 16-bit duty cycle (0-65535)."""
    return (pulse * 65535) // 4095

# ==================== Servo Default Positions ====================
# IMPORTANT: Only change these values to customize servo default positions
CAMERA_LEFT_RIGHT_DEFAULT = 300  # Servo 12: Camera pan (left/right)
CAMERA_UP_DOWN_DEFAULT = 200     # Servo 13: Camera tilt (up/down) (smaller is lower)
LEG_SERVO_DEFAULT = 300          # Servos 0-11: Leg servos

# Individual servo defaults (derived from above constants)
pwm0 = LEG_SERVO_DEFAULT
pwm1 = LEG_SERVO_DEFAULT
pwm2 = LEG_SERVO_DEFAULT
pwm3 = LEG_SERVO_DEFAULT

pwm4 = LEG_SERVO_DEFAULT
pwm5 = LEG_SERVO_DEFAULT
pwm6 = LEG_SERVO_DEFAULT
pwm7 = LEG_SERVO_DEFAULT

pwm8 = LEG_SERVO_DEFAULT
pwm9 = LEG_SERVO_DEFAULT
pwm10 = LEG_SERVO_DEFAULT
pwm11 = LEG_SERVO_DEFAULT

pwm12 = CAMERA_LEFT_RIGHT_DEFAULT
pwm13 = CAMERA_UP_DOWN_DEFAULT
pwm14 = LEG_SERVO_DEFAULT
pwm15 = LEG_SERVO_DEFAULT

# Current servo positions (initialized to base positions)
# These track the actual servo positions for smooth interpolation
servo_current_pos = [
    pwm0, pwm1, pwm2, pwm3,
    pwm4, pwm5, pwm6, pwm7,
    pwm8, pwm9, pwm10, pwm11,
    pwm12, pwm13, pwm14, pwm15
]

"""
change this variables to 0 to reverse all the servos.
"""
set_direction = 1

"""
change these two variables to reverse the direction of the legs.
"""
if set_direction:
    leftSide_direction  = 1
    rightSide_direction = 0
else:
    leftSide_direction  = 0
    rightSide_direction = 1

"""
change these two variables to reverse the height of the legs.
"""
if set_direction:
    leftSide_height  = 0
    rightSide_height = 1
else:
    leftSide_height  = 1
    rightSide_height = 0

"""
change this variable to set the range of the height range.
"""
height_change = 30

"""
change these two variables to adjuest the function for observing.
"""
if set_direction:
    Up_Down_direction = 1
    Left_Right_direction = 1
else:
    Up_Down_direction = 0
    Left_Right_direction = 0

# Camera tracking variables (initialized from defaults)
Left_Right_input = CAMERA_LEFT_RIGHT_DEFAULT
Up_Down_input = CAMERA_UP_DOWN_DEFAULT

# Camera movement limits. Tilt: smaller pulse looks further down.
# Down stops at 165 and up at 270, on the rebuilt mount. Home stays 200.
Left_Right_Max = 500
Left_Right_Min = 100
Up_Down_Max = 270
Up_Down_Min = 165
look_wiggle = 15
move_stu = 1

# Mount correction for every used servo. Channels 0-11 are the legs and stay
# logical in the gait; the offset is added when the pulse is written. Channels
# 12 and 13 are the camera. One Left click adds look_wiggle because
# Left_Right_direction is 1. The file lives on the Pi and is not in git.
HEAD_OFFSET_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'head_offset.json')
# Tracked copy of the last known-good calibration. A fresh Pi copies it once
# when head_offset.json is missing. An existing file is never replaced.
HEAD_OFFSET_DEFAULT_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'head_offset.default.json')
SERVO_CALIB_COUNT = SERVO_CHANNEL_COUNT
DEFAULT_PAN_OFFSET = look_wiggle
DEFAULT_TILT_OFFSET = 0
servo_offset = [0] * SERVO_CALIB_COUNT
# (min, max) physical pulses. Defaults match the limits above until a file says otherwise.
servo_stop = list(default_servo_stops())
# Positive: left step longer in the travel direction, nose yaws right on the way forward.
straight_trim = 0
# mtime of the calibration file last read or written by this process.
# Another program keeps its own copy and re-reads when the file changes.
_calibration_mtime = None
pan_offset = DEFAULT_PAN_OFFSET
tilt_offset = DEFAULT_TILT_OFFSET


def _clamp_int(value, lo, hi):
    return max(lo, min(hi, int(value)))


def _channel_null(channel):
    """Same centers as servo_null(). Kept on the Move constants so home stays one place."""
    if channel == 12:
        return CAMERA_LEFT_RIGHT_DEFAULT
    if channel == 13:
        return CAMERA_UP_DOWN_DEFAULT
    return LEG_SERVO_DEFAULT


def _servo_bounds(channel):
    """Editable pulse limits and the mechanical null, before the mount offset."""
    low, high = servo_stop[channel]
    return low, high, _channel_null(channel)


def _clamp_offset(channel, offset):
    low, high, null = _servo_bounds(channel)
    return _clamp_int(offset, low - null, high - null)


def _sync_head_names():
    """Keep the camera names used by look_home aligned with the offset list."""
    global pan_offset, tilt_offset
    pan_offset = int(servo_offset[12])
    tilt_offset = int(servo_offset[13])


def _sync_stop_names():
    """look_up and look_left still read the camera limit names."""
    global Left_Right_Min, Left_Right_Max, Up_Down_Min, Up_Down_Max
    Left_Right_Min, Left_Right_Max = servo_stop[12]
    Up_Down_Min, Up_Down_Max = servo_stop[13]


def _install_stop(channel, low, high):
    """Store one stop widened so this servo's neutral stays reachable."""
    null = _channel_null(channel)
    center = null + int(servo_offset[channel])
    low, high = normalize_servo_stop(center, low, high)
    servo_stop[channel] = (low, high)
    return low, high


def pan_home():
    """Pan position that looks forward, including the saved mount offset."""
    return _clamp_int(CAMERA_LEFT_RIGHT_DEFAULT + pan_offset, Left_Right_Min, Left_Right_Max)


def tilt_home():
    """Tilt position of the corrected head center."""
    return _clamp_int(CAMERA_UP_DOWN_DEFAULT + tilt_offset, Up_Down_Min, Up_Down_Max)


def _logical_pulse(channel, logical):
    """Pulse for a gait position. Leg channels pick up their mount offset here."""
    low, high, _null = _servo_bounds(channel)
    pulse = int(logical)
    if 0 <= channel <= 11:
        pulse += int(servo_offset[channel])
    return _clamp_int(pulse, low, high)


def save_head_offsets():
    """Write every servo offset and stop next to this module so they survive a restart."""
    _sync_head_names()
    _sync_stop_names()
    payload = {
        'offsets': [int(value) for value in servo_offset],
        'pan': int(pan_offset),
        'tilt': int(tilt_offset),
        'min': [int(servo_stop[channel][0]) for channel in range(SERVO_CALIB_COUNT)],
        'max': [int(servo_stop[channel][1]) for channel in range(SERVO_CALIB_COUNT)],
        'straight': int(straight_trim),
    }
    temporary = HEAD_OFFSET_PATH + '.tmp'
    with open(temporary, 'w', encoding='utf-8') as handle:
        json.dump(payload, handle)
        handle.write('\n')
    os.replace(temporary, HEAD_OFFSET_PATH)
    _note_calibration_mtime()


def _apply_default_offsets():
    global servo_offset
    servo_offset = [0] * SERVO_CALIB_COUNT
    servo_offset[12] = _clamp_offset(12, DEFAULT_PAN_OFFSET)
    servo_offset[13] = _clamp_offset(13, DEFAULT_TILT_OFFSET)
    _sync_head_names()


def _read_stored_stops(payload):
    """Use saved stops when both lists are there. A file without them keeps the current stops.

    The lists are checked completely before any stop changes, so a broken entry
    cannot leave a half-updated calibration.
    """
    mins = payload.get('min') if isinstance(payload, dict) else None
    maxes = payload.get('max') if isinstance(payload, dict) else None
    if not (isinstance(mins, list) and isinstance(maxes, list)):
        return False
    if len(mins) < SERVO_CALIB_COUNT or len(maxes) < SERVO_CALIB_COUNT:
        return False
    parsed = []
    for channel in range(SERVO_CALIB_COUNT):
        parsed.append((int(mins[channel]), int(maxes[channel])))
    for channel, (low, high) in enumerate(parsed):
        _install_stop(channel, low, high)
    return True


def _note_calibration_mtime():
    """Remember the file we just read or wrote so a later check can skip it."""
    global _calibration_mtime
    try:
        _calibration_mtime = os.path.getmtime(HEAD_OFFSET_PATH)
    except OSError:
        _calibration_mtime = None


def _apply_calibration_payload(payload):
    """Copy offsets, stops and the straight trim out of a calibration dict.

    A missing straight key keeps the trim already in memory. A bad straight
    value falls back to 0. A missing or broken stop list leaves the stops alone.
    """
    global servo_offset, straight_trim
    stored = payload.get('offsets')
    if isinstance(stored, list) and len(stored) >= SERVO_CALIB_COUNT:
        for channel in range(SERVO_CALIB_COUNT):
            servo_offset[channel] = int(stored[channel])
    else:
        servo_offset[12] = int(payload.get('pan', servo_offset[12]))
        servo_offset[13] = int(payload.get('tilt', servo_offset[13]))
    try:
        _read_stored_stops(payload)
    except (ValueError, TypeError, AttributeError) as error:
        print(f"[head] stop lists ignored, offsets kept: {error}")
    for channel in range(SERVO_CALIB_COUNT):
        servo_offset[channel] = _clamp_offset(channel, servo_offset[channel])
    try:
        if payload.get('straight') is not None:
            straight_trim = int(payload['straight'])
            straight_trim = max(-STRAIGHT_TRIM_LIMIT, min(STRAIGHT_TRIM_LIMIT, straight_trim))
    except (TypeError, ValueError):
        straight_trim = 0
    _sync_head_names()
    _sync_stop_names()


def _seed_missing_head_offsets():
    """Copy the tracked backup when this machine has no calibration file yet."""
    if os.path.exists(HEAD_OFFSET_PATH):
        return False
    try:
        with open(HEAD_OFFSET_DEFAULT_PATH, 'rb') as source:
            data = source.read()
        temporary = HEAD_OFFSET_PATH + '.tmp'
        with open(temporary, 'wb') as handle:
            handle.write(data)
        os.replace(temporary, HEAD_OFFSET_PATH)
    except OSError as error:
        print(f"[head] default calibration was not copied: {error}")
        return False
    print(f"[head] created {HEAD_OFFSET_PATH} from the default backup")
    return True


def load_head_offsets():
    """Load servo offsets from the Pi.

    A missing file is filled once from head_offset.default.json. If that
    backup is also missing, the old pan default is written. An existing file
    is never replaced by the backup. Stops are optional. A file that only has
    offsets is left untouched, so a restart does not rewrite a calibration
    that was saved before stops existed. A broken stop list is ignored and
    the offsets stay.
    """
    global servo_offset, servo_stop, straight_trim
    _apply_default_offsets()
    servo_stop = list(default_servo_stops())
    straight_trim = 0
    _seed_missing_head_offsets()
    try:
        with open(HEAD_OFFSET_PATH, 'r', encoding='utf-8') as handle:
            payload = json.load(handle)
        if not isinstance(payload, dict):
            raise ValueError('offset file is not an object')
        _apply_calibration_payload(payload)
    except (OSError, ValueError, TypeError, json.JSONDecodeError, AttributeError):
        _apply_default_offsets()
        servo_stop = list(default_servo_stops())
        straight_trim = 0
        try:
            save_head_offsets()
        except OSError as error:
            print(f"[head] Could not write {HEAD_OFFSET_PATH}: {error}")
        _sync_head_names()
        _sync_stop_names()
        print(f"[head] offsets={list(servo_offset)} stops={list(servo_stop)} file={HEAD_OFFSET_PATH}")
        return
    _note_calibration_mtime()
    print(f"[head] offsets={list(servo_offset)} straight={straight_trim} stops={list(servo_stop)} file={HEAD_OFFSET_PATH}")


def reload_head_offsets():
    """Read the calibration again when another program has saved it.

    This never writes the file. A missing or broken file leaves the calibration
    that this process already has. Unsaved edits stay until this process itself
    writes the file, because that write updates the remembered mtime.
    """
    global servo_offset, servo_stop, straight_trim, _calibration_mtime
    try:
        mtime = os.path.getmtime(HEAD_OFFSET_PATH)
    except OSError:
        return False
    if _calibration_mtime is not None and mtime == _calibration_mtime:
        return False
    try:
        with open(HEAD_OFFSET_PATH, 'r', encoding='utf-8') as handle:
            payload = json.load(handle)
        if not isinstance(payload, dict):
            raise ValueError('offset file is not an object')
    except (OSError, ValueError, TypeError, json.JSONDecodeError, AttributeError) as error:
        # Remember this mtime so a gait step does not report the same broken file again.
        _calibration_mtime = mtime
        print(f"[head] calibration reload skipped: {error}")
        return False
    previous_offsets = list(servo_offset)
    previous_stops = list(servo_stop)
    previous_straight = straight_trim
    try:
        _apply_calibration_payload(payload)
    except (ValueError, TypeError, AttributeError) as error:
        servo_offset = previous_offsets
        servo_stop = previous_stops
        straight_trim = previous_straight
        _sync_head_names()
        _sync_stop_names()
        _calibration_mtime = mtime
        print(f"[head] calibration reload skipped: {error}")
        return False
    _calibration_mtime = mtime
    print(f"[head] reloaded offsets={list(servo_offset)} straight={straight_trim} stops={list(servo_stop)}")
    return True


def set_straight_trim(value):
    """Store the straight-walk bias and keep the servo calibration."""
    global straight_trim
    straight_trim = max(-STRAIGHT_TRIM_LIMIT, min(STRAIGHT_TRIM_LIMIT, int(value)))
    save_head_offsets()
    print(f"[head] straight={straight_trim}")
    return straight_trim


def set_servo_offsets(offsets):
    """Store the mount correction for servos 0-13. Does not move them.

    The current stops stay as they are and are written with the offsets,
    so a later save does not drop stops that were already stored.
    """
    global servo_offset
    values = list(offsets)
    if len(values) < SERVO_CALIB_COUNT:
        raise ValueError(f'need {SERVO_CALIB_COUNT} offsets, got {len(values)}')
    for channel in range(SERVO_CALIB_COUNT):
        servo_offset[channel] = _clamp_offset(channel, values[channel])
    _sync_head_names()
    save_head_offsets()
    print(f"[head] saved offsets={list(servo_offset)}")
    return list(servo_offset)


def _raw_physical_position(channel):
    """Pulse last commanded, before the stop clamps it."""
    if channel == 12:
        return int(Left_Right_input)
    if channel == 13:
        return int(Up_Down_input)
    return int(servo_current_pos[channel]) + int(servo_offset[channel])


def _enforce_stop(channel):
    """Move one servo onto its stop when it is standing outside. Skip if already inside."""
    if pwm is None:
        return
    low, high, _null = _servo_bounds(channel)
    current = _raw_physical_position(channel)
    if low <= current <= high:
        return
    edge = low if current < low else high
    set_head_servo(channel, edge)


def set_servo_stop(channel, low, high):
    """Use this stop now. The file is written only by Speichern.

    The servo moves when its current pulse is outside the new stop.
    """
    channel = int(channel)
    if channel < 0 or channel > 13:
        raise ValueError(f'servo channel must be 0-13, got {channel}')
    low, high = _install_stop(channel, low, high)
    _sync_stop_names()
    _enforce_stop(channel)
    print(f"[head] stop channel={channel} min={low} max={high}")
    return low, high


def set_servo_calibration(offsets, mins, maxes):
    """Store offsets and stops together. Move a servo only if it is outside its stop."""
    values = list(offsets)
    low_values = list(mins)
    high_values = list(maxes)
    if len(values) < SERVO_CALIB_COUNT or len(low_values) < SERVO_CALIB_COUNT or len(high_values) < SERVO_CALIB_COUNT:
        raise ValueError('need 14 offsets, 14 mins and 14 maxes')
    for channel in range(SERVO_CALIB_COUNT):
        servo_offset[channel] = int(values[channel])
        _install_stop(channel, low_values[channel], high_values[channel])
        servo_offset[channel] = _clamp_offset(channel, servo_offset[channel])
    _sync_head_names()
    _sync_stop_names()
    save_head_offsets()
    for channel in range(SERVO_CALIB_COUNT):
        _enforce_stop(channel)
    print(f"[head] saved offsets={list(servo_offset)} stops={list(servo_stop)}")
    return list(servo_offset)


def set_head_offsets(pan, tilt):
    """Store a new camera correction and keep the leg offsets. Does not move."""
    servo_offset[12] = _clamp_offset(12, pan)
    servo_offset[13] = _clamp_offset(13, tilt)
    _sync_head_names()
    save_head_offsets()
    print(f"[head] saved pan={pan_offset} tilt={tilt_offset}")
    return pan_offset, tilt_offset


def apply_servo_offset(channel, offset):
    """Use this offset now and move that servo to its corrected neutral.

    The value stays in memory until Speichern writes the file.
    """
    global Left_Right_input, Up_Down_input
    channel = int(channel)
    if channel < 0 or channel > 13:
        raise ValueError(f'servo channel must be 0-13, got {channel}')
    servo_offset[channel] = _clamp_offset(channel, offset)
    _sync_head_names()
    _low, _high, null = _servo_bounds(channel)
    if channel <= 11:
        set_servo_immediate(channel, null)
    else:
        if pwm is None:
            initialize_pwm()
        if channel == 12:
            Left_Right_input = pan_home()
            pwm.channels[12].duty_cycle = _pulse_to_duty_cycle(Left_Right_input)
            servo_current_pos[12] = Left_Right_input
        else:
            Up_Down_input = tilt_home()
            pwm.channels[13].duty_cycle = _pulse_to_duty_cycle(Up_Down_input)
            servo_current_pos[13] = Up_Down_input
    print(f"[head] apply channel={channel} offset={servo_offset[channel]}")
    return servo_offset[channel]


def set_head_servo(channel, position):
    """Move one servo to an absolute test pulse. The stored offset stays."""
    global Left_Right_input, Up_Down_input
    reload_head_offsets()
    if pwm is None:
        initialize_pwm()
    channel = int(channel)
    if channel < 0 or channel > 13:
        raise ValueError(f'servo channel must be 0-13, got {channel}')
    low, high, _null = _servo_bounds(channel)
    position = _clamp_int(position, low, high)
    if channel <= 11:
        # Keep the gait value logical, so the next step does not add the offset twice.
        servo_current_pos[channel] = position - int(servo_offset[channel])
    elif channel == 12:
        Left_Right_input = position
        servo_current_pos[channel] = position
    else:
        Up_Down_input = position
        servo_current_pos[channel] = position
    pwm.channels[channel].duty_cycle = _pulse_to_duty_cycle(position)
    return position


def _camera_home_and_stop(channel):
    """Calibrated home and stop for a camera channel, after a fresh file read."""
    reload_head_offsets()
    channel = int(channel)
    low, high, _null = _servo_bounds(channel)
    if channel == 12:
        return pan_home(), low, high
    if channel == 13:
        return tilt_home(), low, high
    raise ValueError(f'camera channel must be 12 or 13, got {channel}')


def camera_pulse_for_angle(channel, degrees, deg_min, deg_max):
    """Pulse for an angle. 0° is the saved camera home and the ends are the saved stops."""
    home, low, high = _camera_home_and_stop(channel)
    return camera_angle_to_pulse(degrees, deg_min, deg_max, home, low, high)


def camera_angle_from_pulse(channel, pulse, deg_min, deg_max):
    """Angle of a pulse under the same home and stops as camera_pulse_for_angle."""
    home, low, high = _camera_home_and_stop(channel)
    return camera_pulse_to_angle(pulse, deg_min, deg_max, home, low, high)


def _physical_position(channel):
    """Pulse the servo is actually holding, for the calibration sliders."""
    if channel == 12:
        return int(Left_Right_input)
    if channel == 13:
        return int(Up_Down_input)
    return _logical_pulse(channel, servo_current_pos[channel])


def head_offset_report():
    """Offsets, current pulses, then min and max for servos 0-13."""
    offsets = ','.join(str(int(servo_offset[channel])) for channel in range(SERVO_CALIB_COUNT))
    pulses = ','.join(str(_physical_position(channel)) for channel in range(SERVO_CALIB_COUNT))
    mins = ','.join(str(int(servo_stop[channel][0])) for channel in range(SERVO_CALIB_COUNT))
    maxes = ','.join(str(int(servo_stop[channel][1])) for channel in range(SERVO_CALIB_COUNT))
    return f'HEAD_OFFSET:{offsets},{pulses},{mins},{maxes},{int(straight_trim)}\n'


load_head_offsets()
Left_Right_input = pan_home()
Up_Down_input = tilt_home()
abort_current_movement = False  # Flag to immediately abort ongoing movement cycle
arc_factor = 0.7  # Factor to control arc tightness. 0 = straight, 1 = pivot turn on inner leg.

# Global state for continuous, non-blocking movement
gait_phase = 0.0  # Current phase of the walk cycle (0.0 to 1.0)
CYCLE_STEPS = 60  # Number of increments for a full walk cycle

# Global position tracker for smooth continuous movement
# Store actual leg positions (horizontal offsets) instead of just phase
# This allows smooth interpolation when direction changes
_leg_positions = {
    'L1': 0,  # Left front horizontal position
    'L2': 0,  # Left middle horizontal position
    'L3': 0,  # Left rear horizontal position
    'R1': 0,  # Right front horizontal position
    'R2': 0,  # Right middle horizontal position
    'R3': 0   # Right rear horizontal position
}

# Track last movement command to detect changes
_last_command = None
_last_speed_sign = 0
_steps_since_change = 0  # Counter for steps since last direction/command change
_direction_changed = False  # Flag indicating if direction recently changed

# FT40 Phase 4: Track stop duration to decide when to reset phase
_stop_counter = 0  # Counter for how many iterations we\'ve been stopped
_stop_threshold = 30  # Reset phase after ~0.5 seconds of stop (30 iterations at ~60Hz)


"""
change these variable to adjuest the steady function.
"""
steady_range_Min = -40
steady_range_Max = 130
range_Mid = (steady_range_Min+steady_range_Max)/2
X_fix_output = range_Mid
Y_fix_output = range_Mid
steady_X_set = 73

"""
Set PID
"""
P = 5
I = 0.01
D = 0

"""
>>> instantiation <<<
"""
X_pid = PID.PID()
X_pid.SetKp(P)
X_pid.SetKd(I)
X_pid.SetKi(D)
Y_pid = PID.PID()
Y_pid.SetKp(P)
Y_pid.SetKd(I)
Y_pid.SetKi(D)

# Try to initialize PCA9685, use mock mode if hardware not available
pwm = None  # Will be initialized by init_all() or explicit call


def initialize_pwm():
    """
    Initialisiert den PCA9685 Servo-Controller.
    Wird von init_all() automatisch aufgerufen oder kann manuell aufgerufen werden.

    Returns:
        pwm object (Adafruit_PCA9685 or MockPWM)
    """
    global pwm

    if pwm is not None:
        print("⚠️  PCA9685 in Move.py bereits initialisiert - überspringe")
        return pwm

    # Erst RPIservo initialisieren (falls noch nicht geschehen)
    RPIservo.initialize_pwm()

    # Dann eigene pwm-Referenz setzen
    pwm = RPIservo.pwm
    print("✓ Move.py verwendet PCA9685 von RPIservo.py")
    return pwm

kalman_filter_X =  Kalman_filter.Kalman_filter(0.001,0.1)
kalman_filter_Y =  Kalman_filter.Kalman_filter(0.001,0.1)

if MPU6050_AVAILABLE:
    try:
        i2c = busio.I2C(board.SCL, board.SDA)
        sensor = adafruit_mpu6050.MPU6050(i2c)
        # 21 Hz filter in the sensor, fitting the 50 values a second in gyro.py
        sensor.filter_bandwidth = adafruit_mpu6050.Bandwidth.BAND_21_HZ
        mpu6050_connection = 1
    except (ValueError, RuntimeError):
        mpu6050_connection = 0
        sensor = None
else:
    mpu6050_connection = 0
    sensor = None

gyro_reader = gyro.GyroReader(lambda: sensor.gyro) if mpu6050_connection else None


def start_gyro():
    """Read the gyro in the background. Works without servos, may be called again."""
    if gyro_reader is not None:
        gyro_reader.start()

"""
change these two variable to adjuest the steady status.
       (X+)
       /|\
  (Y+)<->(Y-)
        |
       (X-)
Example: If you want the forhead of the robot to point down,
         you need to increase the value target_X.
"""
target_X = 0
target_Y = 0


# ==================== Servo Position Tracking & Smooth Interpolation ====================

def set_servo_smooth(channel, target_pos, steps=0):
    """
    Move servo from current position to target position.
    Automatically updates servo_current_pos[channel].

    Args:
        channel: Servo channel (0-15)
        target_pos: Target PWM position
        steps: Number of interpolation steps (0 = direct move, no interpolation)
    """
    global servo_current_pos

    if channel < 0 or channel > 15:
        return

    current = servo_current_pos[channel]

    # If already at target, just set it. Leg pulses include the mount offset.
    if abs(current - target_pos) < 2:
        pwm.channels[channel].duty_cycle = _pulse_to_duty_cycle(_logical_pulse(channel, target_pos))
        servo_current_pos[channel] = target_pos
        return

    # Direct move (no interpolation) for speed
    if steps == 0:
        pwm.channels[channel].duty_cycle = _pulse_to_duty_cycle(_logical_pulse(channel, target_pos))
        servo_current_pos[channel] = target_pos
    else:
        # Optional interpolation (not recommended in dove functions)
        step_delay = 0.01 # Small delay between interpolation steps (10ms)
        print(f"    [set_servo_smooth] Channel {channel}: Interpolating from {current} to {target_pos} in {steps} steps with delay {step_delay}s")
        for i in range(steps + 1):
            t = i / steps
            pos = int(current + (target_pos - current) * t)
            pwm.channels[channel].duty_cycle = _pulse_to_duty_cycle(_logical_pulse(channel, pos))
            time.sleep(step_delay) # Added sleep here
        # Update tracked position
        servo_current_pos[channel] = target_pos
        print(f"    [set_servo_smooth] Channel {channel}: Interpolation finished at {servo_current_pos[channel]}")


def set_servo_immediate(channel, target_pos):
    """
    Immediately set servo position without interpolation.
    Updates servo_current_pos[channel].

    Args:
        channel: Servo channel (0-15)
        target_pos: Target PWM position
    """
    global servo_current_pos

    if channel < 0 or channel > 15:
        return

    pwm.channels[channel].duty_cycle = _pulse_to_duty_cycle(_logical_pulse(channel, target_pos))
    servo_current_pos[channel] = target_pos


def get_servo_pos(channel):
    """
    Get current servo position.

    Args:
        channel: Servo channel (0-15)

    Returns:
        Current PWM position
    """
    if channel < 0 or channel > 15:
        return 300  # Default
    return servo_current_pos[channel]


def get_servo_positions_info():
    """
    Get formatted string of all servo positions for GUI display.
    Shows positions for the 6 legs (12 servos).

    Returns:
        String with servo positions (e.g., "L1:300,305 L2:310,295 ...")
    """
    # Leg servos:
    # Left_I:   channels 0 (H), 1 (V)
    # Left_II:  channels 2 (H), 3 (V)
    # Left_III: channels 4 (H), 5 (V)
    # Right_I:  channels 6 (H), 7 (V)
    # Right_II: channels 8 (H), 9 (V)
    # Right_III:channels 10 (H), 11 (V)

    return (f"L1:{servo_current_pos[0]},{servo_current_pos[1]} "
            f"L2:{servo_current_pos[2]},{servo_current_pos[3]} "
            f"L3:{servo_current_pos[4]},{servo_current_pos[5]} "
            f"R1:{servo_current_pos[6]},{servo_current_pos[7]} "
            f"R2:{servo_current_pos[8]},{servo_current_pos[9]} "
            f"R3:{servo_current_pos[10]},{servo_current_pos[11]}")


def get_mpu6050_data():
    """
    Get formatted string of MPU6050 sensor data (gyro + accelerometer).

    Returns:
        String with MPU data, rates in degrees per second (see gyro.format_line), e.g.
        "G:1.2,0.5,0.1 A:0.15,0.08,9.81 Y:93.10,512.300,1; V:10,0.1,0.2,8.5,9.1;"
        Or "MPU:N/A" if sensor not connected
    """
    global mpu6050_connection

    if not mpu6050_connection:
        return "MPU:N/A"

    try:
        start_gyro()
        values = gyro_reader.read()
        if values is None:      # just started: give it a moment
            time.sleep(0.1)
            values = gyro_reader.read()
        if values is None:
            return "MPU:ERROR"
        return gyro.format_line(values, sensor.acceleration)
    except Exception as e:
        print(f"⚠ Error reading MPU6050: {e}")
        return "MPU:ERROR"


# ==================== End of Position Tracking ====================


"""
Set a default pwm value for all servos.
"""
for i in range(0,16):
    exec('pwm%d=RPIservo.init_pwm%d'%(i,i))

"""
Get raw data from mpu6050.
"""
def mpu6050Test():
    while 1:
        accel_x, accel_y, accel_z = sensor.acceleration
        print('X=%f,Y=%f,Z=%f'%(accel_x, accel_y, accel_z))
        time.sleep(0.3)

        
def init_all():
    global servo_current_pos, pwm, Left_Right_input, Up_Down_input

    # Initialize PWM if not done yet (lazy initialization)
    if pwm is None:
        initialize_pwm()

    # Leg centers are logical. The mount offset is added in the pulse.
    for channel, logical in enumerate((pwm0, pwm1, pwm2, pwm3, pwm4, pwm5, pwm6, pwm7, pwm8, pwm9, pwm10, pwm11)):
        pwm.channels[channel].duty_cycle = _pulse_to_duty_cycle(_logical_pulse(channel, logical))

    # Head center is the mechanical default plus the mount offset from head_offset.json.
    pwm.channels[12].duty_cycle = _pulse_to_duty_cycle(pan_home())
    pwm.channels[13].duty_cycle = _pulse_to_duty_cycle(tilt_home())
    pwm.channels[14].duty_cycle = _pulse_to_duty_cycle(pwm14)
    pwm.channels[15].duty_cycle = _pulse_to_duty_cycle(pwm15)

    Left_Right_input = pan_home()
    Up_Down_input = tilt_home()

    print(f"🎯 [Move.init_all] Camera servos initialized:")
    print(f"   pan home = {Left_Right_input} (default {CAMERA_LEFT_RIGHT_DEFAULT} + offset {pan_offset})")
    print(f"   tilt home = {Up_Down_input} (default {CAMERA_UP_DOWN_DEFAULT} + offset {tilt_offset})")

    servo_current_pos = [
        pwm0, pwm1, pwm2, pwm3,
        pwm4, pwm5, pwm6, pwm7,
        pwm8, pwm9, pwm10, pwm11,
        Left_Right_input,
        Up_Down_input,
        pwm14, pwm15
    ]

# KEIN automatisches init_all() beim Import!
# Die Servos werden erst initialisiert, wenn init_all() explizit aufgerufen wird
# (z.B. von GUIServer.py oder ROSServer.py)
print("⏸️  Move.py geladen - Servos NICHT initialisiert")
print("   📌 Rufe Move.init_all() auf, um Servos zu aktivieren")


def ctrl_range(raw, max_genout, min_genout):
    if raw > max_genout:
        raw_output = max_genout
    elif raw < min_genout:
        raw_output = min_genout
    else:
        raw_output = raw
    return int(raw_output)

"""
left_I   -<forward>-- right_III
left_II  ---<BODY>---  right_II
left_III -<Backward>-   right_I

            pos=1
           /   \
          /     \
         /       \
    pos=2---pos=3---pos=4

Change the value of wiggle to set the range and direction that the legs moves.
"""

# ==================== Generic Leg Control (Refactored) ====================

# Leg configuration: (horizontal_channel, height_channel, base_h, base_v, is_left_side)
LEG_CONFIG = {
    'left_I':   (0, 1, pwm0, pwm1, True),
    'left_II':  (2, 3, pwm2, pwm3, True),
    'left_III': (4, 5, pwm4, pwm5, True),
    'right_I':  (6, 7, pwm6, pwm7, False),
    'right_II': (8, 9, pwm8, pwm9, False),
    'right_III':(10,11,pwm10,pwm11,False),
}


def leg_control(leg_name, pos, wiggle, height_adjust=0):
    """
    Generic leg control function for all 6 legs.
    Replaces the 6 individual left_I/II/III and right_I/II/III functions.

    Args:
        leg_name: Name of the leg ('left_I', 'left_II', 'left_III', 'right_I', 'right_II', 'right_III')
        pos: Position in walk cycle (0-4)
        wiggle: Movement range (speed parameter)
        height_adjust: Height adjustment for pos=0
    """
    h_channel, v_channel, base_h, base_v, is_left = LEG_CONFIG[leg_name]

    # Determine direction and height flags based on side
    if is_left:
        direction_flag = leftSide_direction
        height_flag = leftSide_height
    else:
        direction_flag = rightSide_direction
        height_flag = rightSide_height

    if pos == 0:
        # Position 0: Height adjustment only
        #pwm.set_pwm(h_channel, 0, base_h)  # Commented out like in original
        if height_flag:
            set_servo_immediate(v_channel, base_v + height_adjust)
        else:
            set_servo_immediate(v_channel, base_v - height_adjust)
    else:
        # Positions 1-4: Full movement cycle
        if direction_flag:
            # Forward direction logic
            if pos == 1:
                set_servo_immediate(h_channel, base_h)
                if height_flag:
                    set_servo_immediate(v_channel, base_v + 3*height_change)
                else:
                    set_servo_immediate(v_channel, base_v - 3*height_change)
            elif pos == 2:
                set_servo_immediate(h_channel, base_h + wiggle)
                if height_flag:
                    set_servo_immediate(v_channel, base_v - height_change)
                else:
                    set_servo_immediate(v_channel, base_v + height_change)
            elif pos == 3:
                set_servo_immediate(h_channel, base_h + int(wiggle/2))  # Halfway to avoid jerk
                if height_flag:
                    set_servo_immediate(v_channel, base_v - height_change)
                else:
                    set_servo_immediate(v_channel, base_v + height_change)
            elif pos == 4:
                set_servo_immediate(h_channel, base_h - wiggle)
                if height_flag:
                    set_servo_immediate(v_channel, base_v - height_change)
                else:
                    set_servo_immediate(v_channel, base_v + height_change)
        else:
            # Reverse direction logic
            if pos == 1:
                set_servo_immediate(h_channel, base_h)
                if height_flag:
                    set_servo_immediate(v_channel, base_v + 3*wiggle)
                else:
                    set_servo_immediate(v_channel, base_v - 3*wiggle)
            elif pos == 2:
                set_servo_immediate(h_channel, base_h - wiggle)
                if height_flag:
                    set_servo_immediate(v_channel, base_v - wiggle)
                else:
                    set_servo_immediate(v_channel, base_v + wiggle)
            elif pos == 3:
                set_servo_immediate(h_channel, base_h - int(wiggle/2))  # Halfway to avoid jerk
                if height_flag:
                    set_servo_immediate(v_channel, base_v - wiggle)
                else:
                    set_servo_immediate(v_channel, base_v + wiggle)
            elif pos == 4:
                set_servo_immediate(h_channel, base_h + wiggle)
                if height_flag:
                    set_servo_immediate(v_channel, base_v - wiggle)
                else:
                    set_servo_immediate(v_channel, base_v + wiggle)


# ==================== Wrapper Functions (for backwards compatibility) ====================
# The old 6 functions are now simple wrappers that call the generic leg_control()

def left_I(pos, wiggle, height_adjust=0):
    """Left leg I - uses generic leg_control"""
    leg_control('left_I', pos, wiggle, height_adjust)


def left_II(pos, wiggle, height_adjust=0):
    """Left leg II - uses generic leg_control"""
    leg_control('left_II', pos, wiggle, height_adjust)


def left_III(pos, wiggle, height_adjust=0):
    """Left leg III - uses generic leg_control"""
    leg_control('left_III', pos, wiggle, height_adjust)


def right_I(pos, wiggle, height_adjust=0):
    """Right leg I - uses generic leg_control"""
    leg_control('right_I', pos, wiggle, height_adjust)


def right_II(pos, wiggle, height_adjust=0):
    """Right leg II - uses generic leg_control"""
    leg_control('right_II', pos, wiggle, height_adjust)


def right_III(pos, wiggle, height_adjust=0):
    """Right leg III - uses generic leg_control"""
    leg_control('right_III', pos, wiggle, height_adjust)


# ==================== OLD IMPLEMENTATIONS REMOVED ====================
# The old 360 lines of duplicated code for the 6 leg functions have been removed.
# They have been replaced by the generic leg_control() function above.
# This removed code duplication and improved maintainability significantly.

def stand():
    reload_head_offsets()
    set_servo_immediate(0,300)
    set_servo_immediate(1,300)
    set_servo_immediate(2,300)
    set_servo_immediate(3,300)
    set_servo_immediate(4,300)
    set_servo_immediate(5,300)
    set_servo_immediate(6,300)
    set_servo_immediate(7,300)
    set_servo_immediate(8,300)
    set_servo_immediate(9,300)
    set_servo_immediate(10,300)
    set_servo_immediate(11,300)


def lower_legs_smoothly(target_vertical_offset=-10, interpolation_steps=10):
    """
    Smoothly lowers all legs to a stable ground position.
    Horizontal servos are also reset to their base position smoothly.

    Args:
        target_vertical_offset: The target vertical offset (e.g., -10)
        interpolation_steps: Number of steps for smooth interpolation.
    """
    global _lower_requested
    print(f"[lower_legs_smoothly] Starting smooth lowering with {interpolation_steps} steps.")
    _lower_requested = True
    if not _lower_feet(interpolation_steps, target_vertical_offset):
        print("[lower_legs_smoothly] Cancelled.")
        return
    _lower_requested = False
    print("[lower_legs_smoothly] Finished smooth lowering.")


def _lower_feet(interpolation_steps=10, target_vertical_offset=-10):
    """Put every foot down together. Returns False if a new walk command cancelled it."""
    steps = max(1, int(interpolation_steps))
    moves = []
    for leg_name_long in LEG_CONFIG.keys():
        _h_channel, v_channel, _base_h, base_v, is_left = LEG_CONFIG[leg_name_long]
        height_flag = leftSide_height if is_left else rightSide_height
        if height_flag:
            target_v_pwm = base_v + target_vertical_offset
        else:
            target_v_pwm = base_v - target_vertical_offset
        moves.append((v_channel, servo_current_pos[v_channel], target_v_pwm))
    for step in range(1, steps + 1):
        if not _lower_requested or not move_stu:
            return False
        for v_channel, current, target_v_pwm in moves:
            if not _lower_requested or not move_stu:
                return False
            pos = int(current + (target_v_pwm - current) * (step / steps))
            set_servo_immediate(v_channel, pos)
        time.sleep(0.01)
    return True


"""
---Dove---
making the servo moves smooth.
"""
def dove_Left_I(horizontal, vertical):
    # Horizontal servo (channel 0)
    if leftSide_direction:
        target_h = pwm0 + horizontal
    else:
        target_h = pwm0 - horizontal
    set_servo_smooth(0, target_h, steps=0)

    # Vertical servo (channel 1)
    if leftSide_height:
        target_v = pwm1 + vertical
    else:
        target_v = pwm1 - vertical
    set_servo_smooth(1, target_v, steps=0)


def dove_Left_II(horizontal, vertical):
    # Horizontal servo (channel 2)
    if leftSide_direction:
        target_h = pwm2 + horizontal
    else:
        target_h = pwm2 - horizontal
    set_servo_smooth(2, target_h, steps=0)

    # Vertical servo (channel 3)
    if leftSide_height:
        target_v = pwm3 + vertical
    else:
        target_v = pwm3 - vertical
    set_servo_smooth(3, target_v, steps=0)


def dove_Left_III(horizontal, vertical):
    # Horizontal servo (channel 4)
    if leftSide_direction:
        target_h = pwm4 + horizontal
    else:
        target_h = pwm4 - horizontal
    set_servo_smooth(4, target_h, steps=0)

    # Vertical servo (channel 5)
    if leftSide_height:
        target_v = pwm5 + vertical
    else:
        target_v = pwm5 - vertical
    set_servo_smooth(5, target_v, steps=0)


def dove_Right_I(horizontal, vertical):
    # Horizontal servo (channel 6)
    if rightSide_direction:
        target_h = pwm6 + horizontal
    else:
        target_h = pwm6 - horizontal
    set_servo_smooth(6, target_h, steps=0)

    # Vertical servo (channel 7)
    if rightSide_height:
        target_v = pwm7 + vertical
    else:
        target_v = pwm7 - vertical
    set_servo_smooth(7, target_v, steps=0)


def dove_Right_II(horizontal, vertical):
    # Horizontal servo (channel 8)
    if rightSide_direction:
        target_h = pwm8 + horizontal
    else:
        target_h = pwm8 - horizontal
    set_servo_smooth(8, target_h, steps=0)

    # Vertical servo (channel 9)
    if rightSide_height:
        target_v = pwm9 + vertical
    else:
        target_v = pwm9 - vertical
    set_servo_smooth(9, target_v, steps=0)


def dove_Right_III(horizontal, vertical):
    # Horizontal servo (channel 10)
    if rightSide_direction:
        target_h = pwm10 + horizontal
    else:
        target_h = pwm10 - horizontal
    set_servo_smooth(10, target_h, steps=0)

    # Vertical servo (channel 11)
    if rightSide_height:
        target_v = pwm11 + vertical
    else:
        target_v = pwm11 - vertical
    set_servo_smooth(11, target_v, steps=0)


def steady_X():
    if leftSide_direction:
        set_servo_immediate(0,pwm0+steady_X_set)
        set_servo_immediate(2,pwm2)
        set_servo_immediate(4,pwm4-steady_X_set)
    else:
        set_servo_immediate(0,pwm0+steady_X_set)
        set_servo_immediate(2,pwm2)
        set_servo_immediate(4,pwm4-steady_X_set)

    if rightSide_direction:
        set_servo_immediate(10,pwm10+steady_X_set)
        set_servo_immediate(8,pwm8)
        set_servo_immediate(6,pwm6-steady_X_set)
    else:
        set_servo_immediate(10,pwm10-steady_X_set)
        set_servo_immediate(8,pwm8)
        set_servo_immediate(6,pwm6+steady_X_set)


def steady():
    global X_fix_output, Y_fix_output
    if mpu6050_connection:
        accel_x, accel_y, accel_z = sensor.acceleration
        X = accel_x
        X = kalman_filter_X.kalman(X)
        Y = accel_y
        Y = kalman_filter_Y.kalman(Y)

        X_fix_output += -X_pid.GenOut(X - target_X)
        X_fix_output = ctrl_range(X_fix_output, steady_range_Max, -steady_range_Max)

        Y_fix_output += -Y_pid.GenOut(Y - target_Y)
        Y_fix_output = ctrl_range(Y_fix_output, steady_range_Max, -steady_range_Max)

        """
        LEFT_I
        """		
        left_I_input = ctrl_range((X_fix_output + Y_fix_output), steady_range_Max, steady_range_Min)
        left_I(0, 35, left_I_input)

        """
        LEFT_II
        """
        left_II_input = ctrl_range((abs(X_fix_output*0.5)+Y_fix_output), steady_range_Max, steady_range_Min)
        left_II(0, 35, left_II_input)

        """
        LEFT_III
        """
        left_III_input = ctrl_range((-X_fix_output + Y_fix_output), steady_range_Max, steady_range_Min)
        left_III(0, 35, left_III_input)

        """
        RIGHT_III
        """
        right_III_input = ctrl_range((X_fix_output - Y_fix_output), steady_range_Max, steady_range_Min)
        right_III(0, 35, right_III_input)

        """
        RIGHT_II
        """
        right_II_input = ctrl_range((abs(-X_fix_output*0.5)-Y_fix_output), steady_range_Max, steady_range_Min)
        right_II(0, 35, right_II_input)
        """
        RIGHT_I
        """
        right_I_input = ctrl_range((-X_fix_output-Y_fix_output), steady_range_Max, steady_range_Min)
        right_I(0, 35, right_I_input)

def look_up(wiggle=look_wiggle):
    global Up_Down_input
    reload_head_offsets()
    old_position = Up_Down_input
    old_left_right = Left_Right_input
    print(f"⬆️  [look_up] U/D={old_position}, L/R={old_left_right}, step={wiggle}")
    if SmoothCamMode:
        # Smooth camera movement with interpolation
        if Up_Down_direction:
            Up_Down_input += wiggle
        else:
            Up_Down_input -= wiggle
        Up_Down_input = ctrl_range(Up_Down_input, Up_Down_Max, Up_Down_Min)

        # Interpolate between old and new position
        for pos in interpolate(old_position, Up_Down_input, steps=8):
            pwm.channels[13].duty_cycle = _pulse_to_duty_cycle(pos)
            time.sleep(0.005)  # 5ms delay between steps = ~40ms total
    else:
        # Direct, fast camera movement
        if Up_Down_direction:
            Up_Down_input += wiggle
        else:
            Up_Down_input -= wiggle
        Up_Down_input = ctrl_range(Up_Down_input, Up_Down_Max, Up_Down_Min)
        pwm.channels[13].duty_cycle = _pulse_to_duty_cycle(Up_Down_input)
    clamped = " (CLAMPED)" if Up_Down_input in (Up_Down_Min, Up_Down_Max) else ""
    print(f"⬆️  [look_up] U/D: {old_position} -> {Up_Down_input}{clamped}, L/R unchanged={Left_Right_input}")

def look_down(wiggle=look_wiggle):
    global Up_Down_input
    reload_head_offsets()
    old_position = Up_Down_input
    old_left_right = Left_Right_input
    print(f"⬇️  [look_down] U/D={old_position}, L/R={old_left_right}, step={wiggle}")
    if SmoothCamMode:
        # Smooth camera movement with interpolation
        if Up_Down_direction:
            Up_Down_input -= wiggle
        else:
            Up_Down_input += wiggle
        Up_Down_input = ctrl_range(Up_Down_input, Up_Down_Max, Up_Down_Min)

        # Interpolate between old and new position
        for pos in interpolate(old_position, Up_Down_input, steps=8):
            pwm.channels[13].duty_cycle = _pulse_to_duty_cycle(pos)
            time.sleep(0.005)  # 5ms delay between steps
    else:
        # Direct, fast camera movement
        if Up_Down_direction:
            Up_Down_input -= wiggle
        else:
            Up_Down_input += wiggle
        Up_Down_input = ctrl_range(Up_Down_input, Up_Down_Max, Up_Down_Min)
        pwm.channels[13].duty_cycle = _pulse_to_duty_cycle(Up_Down_input)
    clamped = " (CLAMPED)" if Up_Down_input in (Up_Down_Min, Up_Down_Max) else ""
    print(f"⬇️  [look_down] U/D: {old_position} -> {Up_Down_input}{clamped}, L/R unchanged={Left_Right_input}")


def look_left(wiggle=look_wiggle):
    global Left_Right_input
    reload_head_offsets()
    old_position = Left_Right_input
    old_up_down = Up_Down_input
    print(f"👈 [look_left] L/R={old_position}, U/D={old_up_down}, step={wiggle}")
    if SmoothCamMode:
        # Smooth camera movement with interpolation
        if Left_Right_direction:
            Left_Right_input += wiggle
        else:
            Left_Right_input -= wiggle
        Left_Right_input = ctrl_range(Left_Right_input, Left_Right_Max, Left_Right_Min)

        # Interpolate between old and new position
        for pos in interpolate(old_position, Left_Right_input, steps=8):
            pwm.channels[12].duty_cycle = _pulse_to_duty_cycle(pos)
            time.sleep(0.005)  # 5ms delay between steps
    else:
        # Direct, fast camera movement
        if Left_Right_direction:
            Left_Right_input += wiggle
        else:
            Left_Right_input -= wiggle
        Left_Right_input = ctrl_range(Left_Right_input, Left_Right_Max, Left_Right_Min)
        pwm.channels[12].duty_cycle = _pulse_to_duty_cycle(Left_Right_input)
    clamped = " (CLAMPED)" if Left_Right_input in (Left_Right_Min, Left_Right_Max) else ""
    print(f"👈 [look_left] L/R: {old_position} -> {Left_Right_input}{clamped}, U/D unchanged={Up_Down_input}")


def look_right(wiggle=look_wiggle):
    global Left_Right_input
    reload_head_offsets()
    old_position = Left_Right_input
    old_up_down = Up_Down_input
    print(f"👉 [look_right] L/R={old_position}, U/D={old_up_down}, step={wiggle}")
    if SmoothCamMode:
        # Smooth camera movement with interpolation
        if Left_Right_direction:
            Left_Right_input -= wiggle
        else:
            Left_Right_input += wiggle
        Left_Right_input = ctrl_range(Left_Right_input, Left_Right_Max, Left_Right_Min)

        # Interpolate between old and new position
        for pos in interpolate(old_position, Left_Right_input, steps=8):
            pwm.channels[12].duty_cycle = _pulse_to_duty_cycle(pos)
            time.sleep(0.005)  # 5ms delay between steps
    else:
        # Direct, fast camera movement
        if Left_Right_direction:
            Left_Right_input -= wiggle
        else:
            Left_Right_input += wiggle
        Left_Right_input = ctrl_range(Left_Right_input, Left_Right_Max, Left_Right_Min)
        pwm.channels[12].duty_cycle = _pulse_to_duty_cycle(Left_Right_input)
    clamped = " (CLAMPED)" if Left_Right_input in (Left_Right_Min, Left_Right_Max) else ""
    print(f"👉 [look_right] L/R: {old_position} -> {Left_Right_input}{clamped}, U/D unchanged={Up_Down_input}")


def look_home():
    """Reset camera to home position (center)"""
    global Left_Right_input, Up_Down_input
    reload_head_offsets()
    old_left_right = Left_Right_input
    old_up_down = Up_Down_input
    print(f"🏠 [look_home] Resetting camera to home position:")
    print(f"   from L/R={old_left_right}, U/D={old_up_down}")
    print(f"   to   L/R={pan_home()} (offset {pan_offset}), U/D={tilt_home()} (offset {tilt_offset})")

    # Only the head. Channels 0-11 are the legs and stay in their current stance.
    Left_Right_input = pan_home()
    Up_Down_input = tilt_home()
    pwm.channels[12].duty_cycle = _pulse_to_duty_cycle(Left_Right_input)
    pwm.channels[13].duty_cycle = _pulse_to_duty_cycle(Up_Down_input)
    servo_current_pos[12] = Left_Right_input
    servo_current_pos[13] = Up_Down_input


def restore_head():
    """Turn the head servos back on at the last commanded pan and tilt.

    Standby sets every channel duty cycle to 0, but it keeps
    Left_Right_input and Up_Down_input. Wakeup must restore those values.
    look_home() stays reserved for an explicit home command.
    """
    global Left_Right_input, Up_Down_input
    reload_head_offsets()
    Left_Right_input = ctrl_range(Left_Right_input, Left_Right_Max, Left_Right_Min)
    Up_Down_input = ctrl_range(Up_Down_input, Up_Down_Max, Up_Down_Min)
    pwm.channels[12].duty_cycle = _pulse_to_duty_cycle(Left_Right_input)
    pwm.channels[13].duty_cycle = _pulse_to_duty_cycle(Up_Down_input)
    print(f"[restore_head] Keeping L/R={Left_Right_input}, U/D={Up_Down_input}")


def relesae():
    for i in range(16):
        pwm.channels[i].duty_cycle = 0


def clean_all():
    for i in range(16):
        pwm.channels[i].duty_cycle = 0


def destroy():
    clean_all()


def interpolate(start, end, steps=10):
    """Interpolate between start and end in 'steps' increments for smooth servo movements"""
    if steps <= 0:
        yield end
        return
    step_size = (end - start) / steps
    for step in range(steps + 1):
        yield int(start + step_size * step)


SmoothMode = 0
SmoothCamMode = 0  # Separate flag for camera smooth mode
steadyMode = 0

step_set = 1
DPI = 15


new_frame = 0
direction_command = MOVE_NO
turn_command = MOVE_NO

# Strafe is a short zigzag: turn, one forward step, turn back, one backward step.
STRAFE_TURN_CYCLES = 2
STRAFE_DRIVE_CYCLES = 1
_strafe_segment = 0
_strafe_cycle_count = 0
_unwind_steps = 0
# False until the first wakeup has put the legs in the initial stance.
_pose_initialized = False
# Stop asks the gait thread to put every foot down. A new walk command clears it.
_lower_requested = False
# After a real stop, do not pull the legs into the steady stance.
_hold_pose = False
_STRAFE_ORDER = {
    CMD_STRAFE_LEFT: ('TL', 'F', 'TR', 'B'),
    CMD_STRAFE_RIGHT: ('TR', 'F', 'TL', 'B'),
}
movement_speed_min = 10
movement_speed_max = 80
movement_speed = 35 # Default movement speed (10-80 range)


# ==================== Speed Control ====================

def set_movement_speed(speed):
    """
    Set the movement speed for walking and turning.

    Args:
        speed: Movement speed (10-150 range)
               - 10: Very slow, careful movements
               - 35: Default speed (balanced)
               - 150: Fast movements (may be less stable)
    """
    global movement_speed
    # Clamp to valid range
    speed = max(10, min(80, int(speed)))
    movement_speed = speed
    print(f"[Move] Movement speed set to {movement_speed}")


def set_arc_factor(factor):
    """
    Set the arc factor for curve movements.

    Args:
        factor: Arc factor (0.0 to 1.0 range)
               - 0.0: Straight movement
               - 1.0: Pivot turn on inner leg
    """
    global arc_factor
    # Clamp to valid range
    factor = max(0.0, min(1.0, float(factor)))
    arc_factor = factor
    print(f"[Move] Arc factor set to {arc_factor}")


# ==================== Helper Functions for Movement ====================

def increment_step():
    """Increment step counter and wrap around"""
    global step_set
    step_set += 1
    if step_set == 5:
        step_set = 1


def handle_stand_or_steady():
    """
    Handle stand command or apply steady mode
    Only called when not moving
    """
    global step_set

    if turn_command == MOVE_NO and direction_command == MOVE_STAND:
        stand()
        step_set = 1
    else:
        steady_X()
        steady()


# ==================== Main Movement Thread ====================

def move_thread():
    """
    Main movement thread. Is called repeatedly by the RobotM thread.
    Performs one small increment of the walk cycle per call, creating smooth,
    continuous movement.
    """
    global gait_phase, direction_command, turn_command, movement_speed_max, movement_speed, steadyMode, abort_current_movement, _last_command, _last_speed_sign, _steps_since_change, _direction_changed, _stop_counter, _strafe_segment, _strafe_cycle_count, _unwind_steps, _lower_requested, _hold_pose

    # Offsets, stops and the straight trim are shared with every other controller.
    reload_head_offsets()

    if not move_stu:
        _lower_requested = False
        rm.pause()
        return

    if _lower_requested:
        finished = _lower_feet(max(5, int(20 - movement_speed / 4)))
        still_stopped = (
            _lower_requested
            and direction_command == MOVE_NO
            and turn_command == MOVE_NO
        )
        if not still_stopped:
            # A new walk command took over. Keep the cycle and do not pause.
            _lower_requested = False
            return
        if finished:
            _lower_requested = False
            rm.pause()
            print(f"[gait] feet down, phase kept at {gait_phase:.2f}")
        return

    if steadyMode and _unwind_steps <= 0:
        steady_X()
        steady()
        return

    # --- Handle abort logic first (moved to the top level) ---
    if abort_current_movement:
        print("[move_thread] ⚡ ABORT FLAG detected. Lowering legs to stable ground position.")
        # Calculate interpolation steps based on movement speed for adaptive smoothness
        # Faster movement speed -> quicker lowering (fewer steps)
        interpolation_steps = min(movement_speed_max, int(movement_speed * 1.5))
        lower_legs_smoothly(target_vertical_offset=-10, interpolation_steps=interpolation_steps)

        # Reset flags and phase after smooth lowering is complete
        abort_current_movement = False  # Reset flag
        steadyMode = 0 # Ensure steady mode is off after stopping movement
        #rm.pause() # Ensure RobotM thread is paused after smooth lowering is complete

        return # IMPORTANT: return here to prevent further movement

    # Snapshot the command this step actually walks. A stop can switch to the
    # return turn while this call is already past the speed choice.
    active_turn = turn_command
    active_direction = direction_command

    # Determine speed and direction for each side
    speed_left = 0
    speed_right = 0
    movement_active = True

    if active_direction == CMD_FORWARD:
        if active_turn == MOVE_NO:  # Forward
            speed_left = -movement_speed
            speed_right = -movement_speed
        elif active_turn == CMD_FORWARD_LEFT_ARC:
            speed_left = -movement_speed * (1 - arc_factor)
            speed_right = -movement_speed
        elif active_turn == CMD_FORWARD_RIGHT_ARC:
            speed_left = -movement_speed
            speed_right = -movement_speed * (1 - arc_factor)
    elif active_direction == CMD_BACKWARD:
        if active_turn == CMD_BACKWARD_LEFT_ARC:
            # Left side backs up faster, so the nose yaws left.
            speed_left = movement_speed
            speed_right = movement_speed * (1 - arc_factor)
        elif active_turn == CMD_BACKWARD_RIGHT_ARC:
            speed_left = movement_speed * (1 - arc_factor)
            speed_right = movement_speed
        else:
            speed_left = movement_speed
            speed_right = movement_speed
    elif active_turn == CMD_LEFT:  # Turn Left on the spot
        speed_left = movement_speed
        speed_right = -movement_speed
    elif active_turn == CMD_RIGHT:  # Turn Right on the spot
        speed_left = -movement_speed
        speed_right = movement_speed
    elif active_turn in _STRAFE_ORDER:
        speed_left, speed_right = _strafe_wheel_speeds(active_turn)
    else:
        movement_active = False

        # Handle abort logic first
        if abort_current_movement:
            print("[move_thread] ⚡ ABORT FLAG detected. Lowering legs to stable ground position.")
            # Calculate interpolation steps based on movement speed for adaptive smoothness
            # Faster movement speed -> quicker lowering (fewer steps)
            interpolation_steps = max(5, int(20 - movement_speed / 4))
            lower_legs_smoothly(target_vertical_offset=-10, interpolation_steps=interpolation_steps)
            
            # Reset flags and phase after smooth lowering is complete
            abort_current_movement = False  # Reset flag
            steadyMode = 0 # Ensure steady mode is off after stopping movement
            # rm.pause() # Pausing the thread is now handled by the calling function.

            return # IMPORTANT: return here to prevent further movement or stand() from overriding    # If no movement command is active, stand still and reset the gait phase

    speed_left, speed_right = apply_straight_trim(speed_left, speed_right, straight_trim)

    if not movement_active:
        # A stop keeps the stride. Only the first stance pulls the legs outward.
        if not _hold_pose:
            handle_stand_or_steady()
        return

    # Movement is active - reset stop counter
    _stop_counter = 0

    # --- FT40 Phase 2: Direction Change Detection ---
    # Detect command change (forward/backward/left/right)
    current_command = (direction_command, turn_command)
    command_changed = (current_command != _last_command) and (_last_command is not None)

    # Detect direction change (forward ↔ backward flip based on speed sign)
    current_direction_value = (speed_left + speed_right) / 2.0
    current_sign = 1 if current_direction_value < 0 else (-1 if current_direction_value > 0 else 0)

    direction_changed = (current_sign != 0 and
                        _last_speed_sign != 0 and
                        current_sign != _last_speed_sign)

    # Update tracking variables
    if command_changed or direction_changed:
        _steps_since_change = 0
        _direction_changed = True
        if direction_changed:
            print(f"[FT40] Direction change detected: {_last_speed_sign} → {current_sign}")
        if command_changed:
            print(f"[FT40] Command change detected: {_last_command} → {current_command}")
    else:
        _steps_since_change += 1
        if _steps_since_change > 10:
            _direction_changed = False

    _last_command = current_command
    _last_speed_sign = current_sign
    # --- End FT40 Phase 2 ---

    # --- Continuous Movement Core Logic ---

    # 1. Advance the gait phase for the next small step
    unwinding_now = _unwind_steps > 0 and active_turn in (CMD_LEFT, CMD_RIGHT)
    gait_phase += 1.0 / CYCLE_STEPS
    if gait_phase > 1.0:
        gait_phase -= 1.0
        if active_turn in _STRAFE_ORDER:
            _advance_strafe_segment(active_turn)

    # 2. Calculate target positions for all legs based on the current phase
    target_positions = calculate_target_positions(gait_phase, speed_left, speed_right)

    # 3. Smoothly move servos towards the calculated target positions
    # A high alpha means the servos will react quickly to target changes.

    # FT40 Phase 3: Variable alpha for smooth transitions during direction changes
    if _direction_changed and _steps_since_change < 5:
        # Gradual transition: Start with gentle interpolation (0.2) and increase to full (1.0) over 5 steps
        # This prevents jerky movements when changing direction
        # Extra gentle first step (0.2) reduces "backward jerk" when switching forward/backward
        alpha = 0.2 + (_steps_since_change / 5.0) * 0.8
        print(f"[FT40] Smooth transition: step={_steps_since_change}, alpha={alpha:.2f}")
    else:
        # Normal continuous movement: high responsiveness
        alpha = 0.9

    for leg in ['L1', 'L2', 'L3', 'R1', 'R2', 'R3']:
        # Get the leg\'s current tracked horizontal position
        current_h_pos = _leg_positions.get(leg, 0)
        target_h_pos = target_positions[leg]['h']
        vertical_pos = target_positions[leg]['v']

        # Interpolate between current and target for smooth transitions
        new_horizontal_pos = int(current_h_pos + alpha * (target_h_pos - current_h_pos))
        
        # Update the tracked position for the next iteration
        _leg_positions[leg] = new_horizontal_pos

        # Apply the new calculated position to the leg\'s servos
        apply_leg_position(leg, new_horizontal_pos, vertical_pos)

    if unwinding_now:
        _unwind_steps -= 1
        if _unwind_steps <= 0:
            _unwind_steps = 0
            turn_command = MOVE_NO
            direction_command = MOVE_NO
            print("[strafe] heading restored")


def _calculate_gait_phase(phase, speed):
    """
    Determines which leg group is in the air/on the ground based on the phase
    and calculates the basic timing and vertical positions.

    Args:
        phase: Current phase in the cycle (0.0 to 1.0)
        speed: Movement amplitude

    Returns:
        A tuple containing:
        - air_group (list of leg names in the air)
        - ground_group (list of leg names on the ground)
        - t (normalized time within the half-cycle, 0.0 to 1.0)
        - v_air (vertical position for air legs)
        - v_ground (vertical position for ground legs)
    """
    group_a = ['L1', 'R2', 'L3']
    group_b = ['R1', 'L2', 'R3']

    if phase < 0.5:
        air_group = group_a
        ground_group = group_b
        t = phase * 2
    else:
        air_group = group_b
        ground_group = group_a
        t = (phase - 0.5) * 2

    v_air = int(3 * abs(speed) * math.sin(t * math.pi))
    v_ground = -10

    return air_group, ground_group, t, v_air, v_ground


def calculate_target_positions(phase, speed_left, speed_right):
    """
    Calculate target horizontal and vertical positions for all legs based on phase and side speeds.
    This single function handles all movement types (forward, backward, turn, arc).

    Args:
        phase (float): Current phase of the walk cycle (0.0 to 1.0).
        speed_left (int): Movement amplitude for the left legs.
        speed_right (int): Movement amplitude for the right legs.

    Returns:
        dict: Dictionary with target positions for each leg: {'L1': {'h': ..., 'v': ...}, ...}
    """
    positions = {}
    # The overall speed determines the leg lift height.
    speed = max(abs(speed_left), abs(speed_right))

    air_group, ground_group, t, v_air, v_ground = _calculate_gait_phase(phase, speed)

    # Calculate horizontal movement for each side
    h_left_air = int(speed_left * math.cos(t * math.pi))
    h_left_ground = -h_left_air

    h_right_air = int(speed_right * math.cos(t * math.pi))
    h_right_ground = -h_right_air

    # Assign positions to all legs
    for leg in ['L1', 'L2', 'L3', 'R1', 'R2', 'R3']:
        is_left = leg.startswith('L')
        if leg in air_group:
            positions[leg] = {'h': h_left_air if is_left else h_right_air, 'v': v_air}
        else:  # in ground_group
            positions[leg] = {'h': h_left_ground if is_left else h_right_ground, 'v': v_ground}

    return positions


def apply_leg_position(leg, horizontal, vertical):
    """
    Apply horizontal and vertical position to a specific leg.

    Args:
        leg: Leg identifier ('L1', 'L2', 'L3', 'R1', 'R2', 'R3')
        horizontal: Horizontal offset (-speed to +speed)
        vertical: Vertical offset (positive = up, negative = down)
    """
    if leg == 'L1':
        dove_Left_I(horizontal, vertical)
    elif leg == 'L2':
        dove_Left_II(horizontal, vertical)
    elif leg == 'L3':
        dove_Left_III(horizontal, vertical)
    elif leg == 'R1':
        dove_Right_I(horizontal, vertical)
    elif leg == 'R2':
        dove_Right_II(horizontal, vertical)
    elif leg == 'R3':
        dove_Right_III(horizontal, vertical)


# ==================== Generic Helper Functions for Movement ====================

def _apply_tripod_group_positions(group_a_h, group_a_v, group_b_h, group_b_v):
    """
    Apply horizontal and vertical positions to both tripod groups.

    Tripod Group A: L1, R2, L3 (front-left, middle-right, rear-left)
    Tripod Group B: R1, L2, R3 (front-right, middle-left, rear-right)

    Args:
        group_a_h: Horizontal position for Group A
        group_a_v: Vertical position for Group A
        group_b_h: Horizontal position for Group B
        group_b_v: Vertical position for Group B
    """
    # Group A (L1, R2, L3)
    dove_Left_I(group_a_h, group_a_v)
    dove_Right_II(group_a_h, group_a_v)
    dove_Left_III(group_a_h, group_a_v)

    # Group B (R1, L2, R3)
    dove_Right_I(group_b_h, group_b_v)
    dove_Left_II(group_b_h, group_b_v)
    dove_Right_III(group_b_h, group_b_v)


def _interpolate_linear(start, end, t):
    """
    Linear interpolation between start and end.

    Args:
        start: Start value
        end: End value
        t: Interpolation parameter (0.0 to 1.0)

    Returns:
        Interpolated integer value
    """
    return int(start + (end - start) * t)


def _interpolate_vertical_arc(speed, t, descending=False):
    """
    Calculate vertical position for smooth arc movement using sine curve.

    Args:
        speed: Movement amplitude
        t: Phase parameter (0.0 to 1.0)
        descending: If True, arc goes from peak to ground (3*speed → 0)
                    If False, arc goes from ground to peak (0 → 3*speed)

    Returns:
        Vertical position as integer
    """
    import math
    if descending:
        # Descending arc: 3*speed → 0
        return int(3 * abs(speed) * math.sin((1 - t) * math.pi))
    else:
        # Ascending arc: 0 → 3*speed → 0 (full sine wave)
        return int(3 * abs(speed) * math.sin(t * math.pi))


class RobotM(threading.Thread):
    def __init__(self, *args, **kwargs):
        super(RobotM, self).__init__(*args, **kwargs)
        self.__flag = threading.Event()
        self.__flag.clear()

    def pause(self):
        self.__flag.clear()

    def resume(self):
        self.__flag.set()

    def run(self):
        while 1:
            self.__flag.wait()
            move_thread()
            # This sleep controls the overall speed of the gait.
            # 0.01 (10ms) -> 100 steps/sec. With 60 steps/cycle -> ~1.6 cycles/sec
            time.sleep(0.01)

rm = RobotM()
rm.start()
rm.pause()


# ==================== Command Input Processing ====================

def _reset_strafe_progress():
    """Start the next sidestep at the first arc."""
    global _strafe_segment, _strafe_cycle_count
    _strafe_segment = 0
    _strafe_cycle_count = 0


def _strafe_yaw_cycles():
    """Signed turn cycles since this strafe started. Positive means the nose is left."""
    if turn_command not in _STRAFE_ORDER:
        return 0.0
    order = _STRAFE_ORDER[turn_command]
    yaw = 0.0
    for index, name in enumerate(order):
        if index < _strafe_segment:
            progress = float(_segment_cycles(name))
        elif index == _strafe_segment:
            progress = _strafe_cycle_count + gait_phase
            progress = min(progress, float(_segment_cycles(name)))
        else:
            break
        if name == 'TL':
            yaw += progress
        elif name == 'TR':
            yaw -= progress
    return yaw


def _unwind_strafe_heading():
    """Turn back to the heading this strafe started from, then return."""
    global _unwind_steps, turn_command, direction_command
    yaw = _strafe_yaw_cycles()
    steps = int(round(abs(yaw) * CYCLE_STEPS))
    if steps < 2:
        return
    _reset_strafe_progress()
    direction_command = MOVE_NO
    turn_command = CMD_RIGHT if yaw > 0 else CMD_LEFT
    _unwind_steps = steps
    way = 'right' if yaw > 0 else 'left'
    print(f"[strafe] unwind {steps} steps {way}, yaw={yaw:.2f} cycles")
    rm.resume()
    deadline = time.time() + steps * 0.05 + 2.0
    while _unwind_steps > 0 and time.time() < deadline:
        time.sleep(0.02)
    if _unwind_steps > 0:
        print(f"[strafe] unwind timed out, {_unwind_steps} steps left")
        _unwind_steps = 0
        turn_command = MOVE_NO
        direction_command = MOVE_NO


def _segment_cycles(name):
    """How many gait cycles the current strafe piece lasts."""
    if name in ('TL', 'TR'):
        return STRAFE_TURN_CYCLES
    return STRAFE_DRIVE_CYCLES


def _strafe_wheel_speeds(command):
    """Code speeds for the current piece. Negative speed drives that side forward."""
    speed = movement_speed
    inner = speed * (1 - arc_factor)
    pieces = {
        'FL': (-inner, -speed),
        'FR': (-speed, -inner),
        'BL': (speed, inner),
        'BR': (inner, speed),
        'TL': (speed, -speed),
        'TR': (-speed, speed),
        'F': (-speed, -speed),
        'B': (speed, speed),
    }
    name = _STRAFE_ORDER[command][_strafe_segment]
    return pieces[name]


def _advance_strafe_segment(command):
    """Count finished gait cycles and move to the next sidestep piece."""
    global _strafe_segment, _strafe_cycle_count
    name = _STRAFE_ORDER[command][_strafe_segment]
    _strafe_cycle_count += 1
    if _strafe_cycle_count < _segment_cycles(name):
        return
    _strafe_cycle_count = 0
    _strafe_segment = (_strafe_segment + 1) % 4
    name = _STRAFE_ORDER[command][_strafe_segment]
    print(f"[strafe] next {name} ({_strafe_segment + 1}/4)")


_last_turn = MOVE_NO


def _cancel_lower():
    """A new walk command takes over before the feet are put down."""
    global _lower_requested
    _lower_requested = False


def _remember_turn(turn):
    """Reset the strafe pattern only when the kind of turn actually changes."""
    global _last_turn
    if turn != _last_turn:
        _reset_strafe_progress()
    _last_turn = turn


def set_direction_and_resume(direction, turn='no'):
    """Set direction command and resume robot movement"""
    global direction_command, turn_command, move_stu
    move_stu = 1
    _cancel_lower()
    _remember_turn(turn)
    direction_command = direction
    turn_command = turn
    rm.resume()


def set_turn_and_resume(turn):
    """Set turn command and resume robot movement"""
    global turn_command, direction_command, move_stu
    move_stu = 1
    _cancel_lower()
    _remember_turn(turn)
    direction_command = MOVE_NO # Ensure no conflicting forward/backward command
    turn_command = turn
    rm.resume()


def _request_lower_if_idle():
    """Put the feet down only when awake and no walk command is still active."""
    global _lower_requested, _hold_pose
    if not move_stu:
        return
    walking = direction_command in (CMD_FORWARD, CMD_BACKWARD)
    turning = turn_command not in (MOVE_NO, MOVE_STAND)
    if walking or turning:
        return
    _hold_pose = True
    _lower_requested = True
    rm.resume()


def set_direction_and_pause(direction):
    """Stop forward/back. Feet go down unless another gait is still commanded."""
    global direction_command
    _unwind_strafe_heading()
    direction_command = MOVE_NO
    print(f"[set_direction_and_pause] Stop ({direction}), phase {gait_phase:.2f}")
    _request_lower_if_idle()


def set_turn_and_pause():
    """Stop turning and forward/back, then put the feet down."""
    global turn_command, direction_command
    _unwind_strafe_heading()
    turn_command = MOVE_NO
    direction_command = MOVE_NO
    print(f"[set_turn_and_pause] Stop, phase {gait_phase:.2f}")
    _request_lower_if_idle()


def handle_movement_command(command):
    """Handle movement commands (forward, backward, stand, left, right, no)"""

    movement_commands = {
        'forward': lambda: set_direction_and_resume('forward', 'no'),
        'backward': lambda: set_direction_and_resume('backward', 'no'),
        'stand': lambda: set_direction_and_pause('stand'),
        'left': lambda: set_turn_and_resume('left'),
        'right': lambda: set_turn_and_resume('right'),
        CMD_STRAFE_LEFT: lambda: set_turn_and_resume(CMD_STRAFE_LEFT),
        CMD_STRAFE_RIGHT: lambda: set_turn_and_resume(CMD_STRAFE_RIGHT),
        CMD_FORWARD_LEFT_ARC: lambda: set_direction_and_resume(CMD_FORWARD, CMD_FORWARD_LEFT_ARC),
        CMD_FORWARD_RIGHT_ARC: lambda: set_direction_and_resume(CMD_FORWARD, CMD_FORWARD_RIGHT_ARC),
        CMD_BACKWARD_LEFT_ARC: lambda: set_direction_and_resume(CMD_BACKWARD, CMD_BACKWARD_LEFT_ARC),
        CMD_BACKWARD_RIGHT_ARC: lambda: set_direction_and_resume(CMD_BACKWARD, CMD_BACKWARD_RIGHT_ARC),
        'no': lambda: set_turn_and_pause(),
    }

    if command in movement_commands:
        movement_commands[command]()
        return True
    return False


def handle_mode_command(command):
    """
    Handle mode commands (camera, steady).

    Note: slow/fast removed - movement is always smooth now.
    """
    global SmoothMode, SmoothCamMode, steadyMode

    # Legacy slow/fast support (does nothing, just sets flag for backwards compat)
    if command == 'slow':
        SmoothMode = 1  # Keep for backwards compatibility
        return True
    elif command == 'fast':
        SmoothMode = 0  # Keep for backwards compatibility
        return True
    # Camera smooth mode (independent from movement)
    elif command == CMD_SMOOTH_CAM:
        SmoothCamMode = 1
        return True
    elif command == CMD_SMOOTH_CAM_OFF:
        SmoothCamMode = 0
        return True
    # Steady camera mode
    elif command == CMD_STEADY_CAMERA:
        steadyMode = 1
        rm.resume()
        return True
    elif command == CMD_STEADY_CAMERA_OFF:
        steadyMode = 0
        rm.pause()
        return True

    return False


def commandInput(command_input):
    """
    Process command input from GUI/controller

    Commands:
        Movement: forward, backward, stand, left, right, no
        Modes: slow, fast, smoothCam, smoothCamOff, steadyCamera, steadyCameraOff
    """
    # Every caller, including ROS and the web server, uses the stored calibration.
    reload_head_offsets()
    # Mode commands can always be executed
    if handle_mode_command(command_input):
        return

    # Movement commands only when not in steady camera mode
    if steadyMode == 0:
        handle_movement_command(command_input)


def standby():
    """
    Put all servos into standby mode - stops PWM signals.
    Servos become 'soft' and can be moved by hand.
    Saves power while keeping the Pi running.
    """
    print("🔋 Moving servos to STANDBY mode")
    global move_stu, direction_command, turn_command, _unwind_steps, abort_current_movement, steadyMode
    move_stu = 0  # Stop any ongoing movement
    _cancel_lower()
    direction_command = MOVE_NO
    turn_command = MOVE_NO
    _unwind_steps = 0
    abort_current_movement = False
    steadyMode = 0

    # Pause the RobotM thread to stop all movement and let any in-flight tick exit
    print("[STANDBY] Pausing RobotM thread")
    rm.pause()
    time.sleep(0.015)

    # Stop PWM signals on all channels
    for channel in range(16):
        pwm.channels[channel].duty_cycle = 0

    print("✓ All servos in STANDBY - legs are soft, low power consumption")


def _restore_leg_pose():
    """Power the leg servos at the last commanded angles. Channels 0-11 only."""
    for channel in range(12):
        set_servo_immediate(channel, servo_current_pos[channel])
    print(f"[wakeup] Restored leg pose, gait phase {gait_phase:.2f}")


def wakeup():
    """
    Wake the servos.

    The first wakeup puts the legs in the initial stance. After that, wakeup
    returns them to the angles they had when they were switched off, including
    a gait cycle that was only half finished.
    """
    print("⚡ WAKEUP")
    global direction_command, turn_command, step_set, move_stu, _pose_initialized, _hold_pose

    move_stu = 1

    if not _pose_initialized:
        direction_command = MOVE_NO
        turn_command = MOVE_NO
        _hold_pose = False
        step_set = 1
        stand()
        restore_head()
        _pose_initialized = True
        # The running thread applies the steady stance while no gait is commanded.
        print("[WAKEUP] Initial stance")
        rm.resume()
        return

    direction_command = MOVE_NO
    _restore_leg_pose()
    restore_head()
    # Stay paused. Resuming here would pull the legs into the steady stance.
    rm.pause()
    print("[WAKEUP] Legs held at the previous angles")
