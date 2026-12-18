"""
Protocol Constants for Adeept RaspClaws Communication

This module defines all command strings used for communication between
the GUI Client and the GUIServer. Using constants ensures consistency
and prevents typos.

Author: schmiereck
Date: 2026-01-20
"""

# ==================== Movement Commands ====================
# Commands sent from GUI to control robot movement

# Direction commands (forward/backward)
CMD_FORWARD = 'forward'
CMD_BACKWARD = 'backward'
CMD_DIRECTION_STOP = 'DS'  # Stop forward/backward movement

# Turn commands (left/right rotation)
CMD_LEFT = 'left'
CMD_RIGHT = 'right'
CMD_TURN_STOP = 'TS'  # Stop turning

# Strafe commands (side movement). The gait is a short zigzag:
# turn, one step forward, turn back, one step backward.
CMD_STRAFE_LEFT = 'strafeLeft'
CMD_STRAFE_RIGHT = 'strafeRight'

# Arc movement commands (forward and turn)
CMD_FORWARD_LEFT_ARC = 'forwardLeftArc'
CMD_FORWARD_RIGHT_ARC = 'forwardRightArc'
CMD_BACKWARD_LEFT_ARC = 'backwardLeftArc'
CMD_BACKWARD_RIGHT_ARC = 'backwardRightArc'

# Internal movement commands (used in Move.py)
MOVE_STAND = 'stand'  # Stand still position
MOVE_NO = 'no'  # No movement command

# Speed and arc commands
CMD_SET_SPEED = 'setSpeed:'  # Set movement speed (format: "setSpeed:35")
CMD_SET_ARC_FACTOR = 'setArcFactor:'  # Set arc factor (format: "setArcFactor:0.7")
CMD_FAST = 'fast'  # Fast movement mode (higher speed)
CMD_SLOW = 'slow'  # Slow movement mode (smooth, lower speed)


# ==================== Camera Commands ====================
# Commands to control camera pan/tilt servos

CMD_LOOK_UP = 'lookUp'
CMD_LOOK_DOWN = 'lookDown'
CMD_LOOK_LEFT = 'lookLeft'
CMD_LOOK_RIGHT = 'lookRight'
CMD_LOOK_HOME = 'lookHome'  # Center camera position, including the saved mount offset

# Servo mount correction for channels 0-13. The offset file stays on the Pi.
# Query reply: "HEAD_OFFSET:<14 offsets>,<14 current pulses>,<14 mins>,<14 maxes>\n"
# A reply without the last 28 numbers is the older offsets-and-pulses line.
# Save: "setHeadOffset:<14 offsets>,<14 mins>,<14 maxes>" writes both and moves a
# servo only when it stands outside its new stop. 14 numbers still save offsets
# only. Two numbers still mean pan,tilt.
# Apply one typed offset and move that servo to its corrected neutral, no reply:
# "applyOffset:<channel>,<offset>"
# One stop, memory only, then the full HEAD_OFFSET line:
# "setServoStop:<channel>,<min>,<max>"
# Live test: "setHeadPos:<channel>,<position>" (no reply, so a slider is not pulled back)
CMD_HEAD_OFFSET_QUERY = 'headOffset?'
CMD_SET_HEAD_OFFSET = 'setHeadOffset:'
CMD_APPLY_SERVO_OFFSET = 'applyOffset:'
CMD_SET_HEAD_POS = 'setHeadPos:'
CMD_SET_SERVO_STOP = 'setServoStop:'
# Straight-walk trim. Positive lengthens the left step in the travel direction,
# so the nose yaws right and a left drift shrinks. "setStraight:<int>"
CMD_SET_STRAIGHT_TRIM = 'setStraight:'
STRAIGHT_TRIM_LIMIT = 15

# Driver envelope from RPIservo minPos/maxPos. Editable stops stay inside it.
SERVO_CHANNEL_COUNT = 14
SERVO_PULSE_MIN = 100
SERVO_PULSE_MAX = 520


def servo_null(channel):
    """Mechanical center before the mount offset. Tilt is 200, the others are 300."""
    if int(channel) == 13:
        return 200
    return 300


def default_servo_stops():
    """Pulse min and max for channels 0-13 before anyone edits them."""
    stops = []
    for channel in range(SERVO_CHANNEL_COUNT):
        if channel == 12:
            stops.append((SERVO_PULSE_MIN, 500))
        elif channel == 13:
            stops.append((165, 270))
        else:
            stops.append((SERVO_PULSE_MIN, SERVO_PULSE_MAX))
    return stops


def normalize_servo_stop(center, low, high):
    """Clamp a stop into 100..520 and keep the neutral pulse inside it.

    center is the physical neutral, null plus the mount offset. Ends outside
    the driver envelope are pulled in. A reversed pair is swapped. The two
    ends stay at least one pulse apart. When center itself lies in the
    envelope, the stop widens until that pulse is allowed.
    """
    center = int(center)
    low = max(SERVO_PULSE_MIN, min(SERVO_PULSE_MAX, int(low)))
    high = max(SERVO_PULSE_MIN, min(SERVO_PULSE_MAX, int(high)))
    if low > high:
        low, high = high, low
    if high <= low:
        if low >= SERVO_PULSE_MAX:
            low = SERVO_PULSE_MAX - 1
            high = SERVO_PULSE_MAX
        else:
            high = low + 1
    if SERVO_PULSE_MIN <= center <= SERVO_PULSE_MAX:
        if center < low:
            low = center
        if center > high:
            high = center
    return low, high


def apply_straight_trim(speed_left, speed_right, trim):
    """Bias a straight step so the nose can be steered off a drift.

    Positive trim lengthens the left step in the travel direction and
    shortens the right step. On the way forward that yaws the nose right.
    Turns, arcs and the zigzag pieces already differ on purpose and are
    left alone. Both sides keep the commanded direction.
    """
    speed_left = int(speed_left)
    speed_right = int(speed_right)
    trim = int(trim)
    if speed_left != speed_right or speed_left == 0 or trim == 0:
        return speed_left, speed_right
    room = abs(speed_left) - 1
    if room < 1:
        return speed_left, speed_right
    trim = max(-STRAIGHT_TRIM_LIMIT, min(STRAIGHT_TRIM_LIMIT, trim))
    trim = max(-room, min(room, trim))
    if speed_left < 0:
        return speed_left - trim, speed_right + trim
    return speed_left + trim, speed_right - trim


def camera_angle_to_pulse(degrees, deg_min, deg_max, home, low, high):
    """Map an angle onto a servo stop. 0° is the calibrated home.

    Positive degrees run from home toward high, negative degrees toward low.
    The angle stays inside deg_min..deg_max and the pulse stays inside the stop.
    """
    degrees = float(degrees)
    deg_min = float(deg_min)
    deg_max = float(deg_max)
    home = int(home)
    low = int(low)
    high = int(high)
    if low > high:
        low, high = high, low
    if deg_min > deg_max:
        deg_min, deg_max = deg_max, deg_min
    if degrees < deg_min:
        degrees = deg_min
    elif degrees > deg_max:
        degrees = deg_max
    if degrees >= 0.0:
        span = deg_max if deg_max != 0.0 else 1.0
        pulse = home + (degrees / span) * (high - home)
    else:
        span = deg_min if deg_min != 0.0 else -1.0
        pulse = home - (degrees / span) * (home - low)
    return max(low, min(high, int(round(pulse))))


def camera_pulse_to_angle(pulse, deg_min, deg_max, home, low, high):
    """Inverse of camera_angle_to_pulse. A pulse outside the stop is pulled in first."""
    pulse = int(pulse)
    home = int(home)
    low = int(low)
    high = int(high)
    deg_min = float(deg_min)
    deg_max = float(deg_max)
    if low > high:
        low, high = high, low
    if deg_min > deg_max:
        deg_min, deg_max = deg_max, deg_min
    if pulse < low:
        pulse = low
    elif pulse > high:
        pulse = high
    if pulse >= home:
        span = high - home
        if span <= 0 or deg_max == 0.0:
            return 0.0
        return deg_max * (pulse - home) / span
    span = home - low
    if span <= 0 or deg_min == 0.0:
        return 0.0
    return deg_min * (home - pulse) / span

# Camera stop commands
CMD_LR_STOP = 'LRstop'  # Stop left/right pan
CMD_UD_STOP = 'UDstop'  # Stop up/down tilt

# Camera modes
CMD_STEADY_CAMERA = 'steadyCamera'  # Enable camera stabilization
CMD_STEADY_CAMERA_OFF = 'steadyCameraOff'  # Disable camera stabilization
CMD_SMOOTH_CAM = 'smoothCam'  # Enable smooth camera movement
CMD_SMOOTH_CAM_OFF = 'smoothCamOff'  # Disable smooth camera movement


# ==================== Power Management Commands ====================
# Commands to control servo and camera power states

CMD_SERVO_STANDBY = 'servo_standby'  # Put servos in low-power standby mode
CMD_SERVO_WAKEUP = 'servo_wakeup'  # Wake servos from standby
CMD_CAMERA_PAUSE = 'camera_pause'  # Pause video streaming
CMD_CAMERA_RESUME = 'camera_resume'  # Resume video streaming


# ==================== LED Commands ====================
# Commands to control WS2812 RGB LEDs

CMD_POLICE = 'police'  # Police light effect
CMD_POLICE_OFF = 'policeOff'  # Turn off police light effect


# ==================== Switch Commands ====================
# Commands to control GPIO relay switches

CMD_SWITCH_1_ON = 'Switch_1_on'
CMD_SWITCH_1_OFF = 'Switch_1_off'
CMD_SWITCH_2_ON = 'Switch_2_on'
CMD_SWITCH_2_OFF = 'Switch_2_off'
CMD_SWITCH_3_ON = 'Switch_3_on'
CMD_SWITCH_3_OFF = 'Switch_3_off'


# ==================== Computer Vision Commands ====================
# Commands for computer vision features

CMD_FIND_COLOR = 'findColor'  # Enable color tracking
CMD_MOTION_GET = 'motionGet'  # Enable motion detection
CMD_CVFL = 'CVFL'  # Find line mode (line following)
CMD_STOP_CV = 'stopCV'  # Stop all CV features


# ==================== Status Response Strings ====================
# Status messages sent FROM server TO client

STATUS_SERVO_STANDBY = 'servoStandby'  # Servos are in standby mode
STATUS_SERVO_WAKEUP = 'servoWakeup'  # Servos are awake
STATUS_CAMERA_PAUSED = 'cameraPaused'  # Camera is paused
STATUS_CAMERA_RESUMED = 'cameraResumed'  # Camera is resumed
STATUS_VIDEO_READY = 'VIDEO_READY'  # Video stream is ready
STATUS_INFO_PREFIX = 'INFO:'  # Prefix for system info messages
STATUS_HEAD_OFFSET = 'HEAD_OFFSET:'  # Offsets, pulses, and the saved servo stops


# ==================== Command Mapping ====================
# Maps GUI commands to internal Move.py commands

GUI_TO_MOVE_COMMAND_MAP = {
    CMD_FORWARD: CMD_FORWARD,
    CMD_BACKWARD: CMD_BACKWARD,
    CMD_DIRECTION_STOP: MOVE_STAND,
    CMD_LEFT: CMD_LEFT,
    CMD_RIGHT: CMD_RIGHT,
    CMD_TURN_STOP: MOVE_NO,
    CMD_STRAFE_LEFT: CMD_STRAFE_LEFT,  # Sidestep by turn and a short step
    CMD_STRAFE_RIGHT: CMD_STRAFE_RIGHT,  # Sidestep by turn and a short step
    CMD_FORWARD_LEFT_ARC: CMD_FORWARD_LEFT_ARC,  # Forward left arc
    CMD_FORWARD_RIGHT_ARC: CMD_FORWARD_RIGHT_ARC,  # Forward right arc
    CMD_BACKWARD_LEFT_ARC: CMD_BACKWARD_LEFT_ARC,  # Backward left arc
    CMD_BACKWARD_RIGHT_ARC: CMD_BACKWARD_RIGHT_ARC,  # Backward right arc
}
