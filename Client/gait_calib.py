"""Search leg-height offsets that calm roll and pitch while walking.

The procedure is the one that improved the gait on the bench: one baseline
walk, then plus and minus a fixed step on the tripod, pitch and roll axes.
A candidate replaces the current best only when its gyro score is clearly
lower. The winner is stored only if a repeat still beats a second baseline.
Horizontal leg offsets and the camera offsets are never changed.
"""
import re
import threading
import time

HEIGHT_CHANNELS = (1, 3, 5, 7, 9, 11)
# Vertical channels. Right front is 11 and right rear is 7.
LF, LM, LR = 1, 3, 5
RR, RM, RF = 7, 9, 11
TRIPOD_A = (LF, RM, LR)  # front-left, mid-right, rear-left
TRIPOD_B = (RR, LM, RF)  # rear-right, mid-left, front-right
FRONT = (LF, RF)
REAR = (LR, RR)
LEFT = (LF, LM, LR)
RIGHT = (RR, RM, RF)

AXES = (
    ('Dreibein', TRIPOD_A, TRIPOD_B),
    ('Nick', FRONT, REAR),
    ('Roll', LEFT, RIGHT),
)

STEP = 15
KEEP_RATIO = 0.92
HEIGHT_LIMIT = 40
MIN_SAMPLES = 8
WALK_S = 16
SPEED = 35
SETTLE_S = 2.0
TAIL_S = 0.2
PAUSE_S = 2.2
COMMAND_GAP_S = 0.12

# Newer robots add means and variances of the last 0.2 s to each status line,
# taken from 50 values a second (Server/gyro.py). The semicolon marks a number
# that arrived completely.
_SPREAD = re.compile(r'V:(\d+),(-?[\d.]+),(-?[\d.]+),([\d.]+),([\d.]+);')


class CalibAborted(Exception):
    """The user stopped the search. Heights must be put back."""


def clamp_height(value):
    return max(-HEIGHT_LIMIT, min(HEIGHT_LIMIT, int(value)))


def shift(base, plus, minus, sign, step=STEP):
    """Add the step to one group and subtract it from the other."""
    heights = dict(base)
    for channel in plus:
        heights[channel] = clamp_height(heights[channel] + sign * step)
    for channel in minus:
        heights[channel] = clamp_height(heights[channel] - sign * step)
    return heights


def rms(values):
    if not values:
        return None
    mean = sum(values) / len(values)
    return (sum((value - mean) ** 2 for value in values) / len(values)) ** 0.5


def parse_spread(text):
    """(count, mean x, mean y, variance x, variance y) of a status line, None from an older robot."""
    found = _SPREAD.search(text)
    if found is None:
        return None
    try:
        spread = (int(found.group(1)),) + tuple(float(value) for value in found.groups()[1:])
    except ValueError:
        return None
    return spread if spread[0] > 0 else None


def _pooled_rms(spreads, axis):
    """RMS around the common mean of all values behind the spreads. axis 0 is x, 1 is y."""
    total = sum(spread[0] for spread in spreads)
    mean = sum(spread[0] * spread[1 + axis] for spread in spreads) / total
    return (sum(spread[0] * (spread[3 + axis] + (spread[1 + axis] - mean) ** 2) for spread in spreads) / total) ** 0.5


def score_rows(rows):
    """RMS of gyro X plus RMS of gyro Y. None when the walk has too few samples.

    rows are (time, gyro_x, gyro_y) or (time, gyro_x, gyro_y, spread). With a
    spread in every row all values the robot took count, not only the one per
    status line; the score means the same but is less noisy. The mean is
    removed, so a steady bias does not count as wobble.
    """
    if len(rows) < MIN_SAMPLES:
        return None
    spreads = [row[3] for row in rows if len(row) > 3 and row[3] is not None]
    if len(spreads) == len(rows):
        return _pooled_rms(spreads, 0) + _pooled_rms(spreads, 1)
    roll = rms([row[1] for row in rows])
    pitch = rms([row[2] for row in rows])
    return roll + pitch


def merge_offsets(original, heights):
    """Copy height channels into the full 14-offset list. Everything else stays."""
    full = list(original)
    for channel in HEIGHT_CHANNELS:
        full[channel] = clamp_height(heights[channel])
    return full


def _better(score, best_score):
    return score is not None and score < best_score * KEEP_RATIO


class StreamSink:
    """Gyro samples and offset replies from the GUI connection thread."""

    def __init__(self):
        self._samples = []
        self._offsets = None
        self._event = threading.Event()
        self._lock = threading.Lock()

    def gyro(self, stamp, gyro_x, gyro_y, spread=None):
        with self._lock:
            self._samples.append((stamp, gyro_x, gyro_y, spread))
            if len(self._samples) > 4000:
                del self._samples[:1000]

    def offsets(self, values):
        with self._lock:
            self._offsets = list(values)
        self._event.set()

    def between(self, start, end):
        with self._lock:
            return [row for row in self._samples if start <= row[0] <= end]

    def fresh(self, now, max_age):
        with self._lock:
            if not self._samples:
                return False
            return now - self._samples[-1][0] <= max_age

    def arm_offsets(self):
        self._event.clear()

    def wait_offsets(self, timeout):
        if not self._event.wait(timeout):
            return None
        with self._lock:
            if self._offsets is None:
                return None
            return list(self._offsets)


def run_session(send, sink, abort, log, wake, restore_speed):
    """Walk the search. Restore the previous heights unless a winner was saved.

    send(command) writes one raw command. abort() is true when the user stops.
    wake is true when the servos are currently in standby. restore_speed is the
    slider value to put back afterwards.
    """
    saved = False
    original = None

    def send_gap(command):
        send(command)
        time.sleep(COMMAND_GAP_S)

    def drain(seconds):
        end = time.time() + seconds
        while time.time() < end:
            if abort():
                raise CalibAborted()
            time.sleep(0.2)

    def query():
        sink.arm_offsets()
        send_gap('headOffset?')
        offsets = sink.wait_offsets(2.5)
        if offsets is None or len(offsets) < 14:
            raise RuntimeError('Keine Offset-Antwort vom Roboter')
        return offsets

    def restore_heights():
        if original is None:
            return
        for channel in HEIGHT_CHANNELS:
            send_gap(f'applyOffset:{channel},{int(original[channel])}')

    try:
        send_gap('DS')
        send_gap('TS')
        drain(0.4)
        if wake:
            log('Servos einschalten')
            send_gap('servo_wakeup')
            drain(0.5)
        send_gap(f'setSpeed:{SPEED}')
        log('Warte auf das Gyroskop')
        deadline = time.time() + 15.0
        while time.time() < deadline:
            if abort():
                raise CalibAborted()
            if sink.fresh(time.time(), 1.5):
                break
            time.sleep(0.2)
        else:
            raise RuntimeError('Kein Gyroskop-Signal')

        original = query()
        base = {channel: int(original[channel]) for channel in HEIGHT_CHANNELS}
        log('Höhen ' + ' '.join(str(base[channel]) for channel in HEIGHT_CHANNELS))

        def measure(name, heights):
            if abort():
                raise CalibAborted()
            for channel in HEIGHT_CHANNELS:
                send_gap(f'applyOffset:{channel},{clamp_height(heights[channel])}')
            got = query()
            want = [clamp_height(heights[channel]) for channel in HEIGHT_CHANNELS]
            have = [int(got[channel]) for channel in HEIGHT_CHANNELS]
            if have != want:
                raise RuntimeError(f'Offset nicht übernommen: {want} / {have}')
            log(f'Lauf {name}')
            rows = []
            for command in ('forward', 'backward'):
                start = time.time()
                send_gap(command)
                drain(WALK_S)
                send_gap('DS')
                drain(PAUSE_S)
                rows.extend(sink.between(start + SETTLE_S, start + WALK_S - TAIL_S))
            score = score_rows(rows)
            if score is None:
                log(f'{name}: zu wenige Messwerte')
            else:
                log(f'{name}: {score:.2f}')
            return score

        outcome = search(measure, base)
        if outcome['saved']:
            full = merge_offsets(original, outcome['heights'])
            send_gap('setHeadOffset:' + ','.join(str(int(value)) for value in full))
            saved = True
            outcome['full'] = full
            log(
                f'Gespeichert. Score {outcome["score"]:.2f}, '
                f'Ausgang {outcome["baseline"]:.2f}'
            )
        else:
            log(f'Nichts gespeichert. Score {outcome["score"]:.2f}')
        outcome['aborted'] = False
        outcome['original'] = original
        return outcome
    except CalibAborted:
        log('Abgebrochen. Höhen werden auf den Ausgang zurückgesetzt.')
        return {'saved': False, 'aborted': True, 'original': original, 'heights': None}
    finally:
        if not saved:
            try:
                restore_heights()
            except Exception as error:
                log(f'Höhen konnten nicht zurückgesetzt werden: {error}')
        try:
            send_gap('DS')
            send_gap('TS')
            send_gap(f'setSpeed:{int(restore_speed)}')
        except Exception as error:
            log(f'Stopp fehlgeschlagen: {error}')


def search(measure, base):
    """Run the bench procedure.

    measure(name, heights) walks and returns a score, or None when the gyro
    stream was unusable. It raises CalibAborted when the user stops.
    Returns a dict with heights, saved, baseline, score and trials.
    """
    best = dict(base)
    trials = []

    def attempt(name, heights):
        score = measure(name, heights)
        trials.append((name, score, dict(heights)))
        return score

    baseline = attempt('Ausgang', best)
    if baseline is None:
        raise RuntimeError('Ausgangslauf ohne Gyroskop-Daten')
    best_score = baseline

    for name, plus, minus in AXES:
        for sign, label in ((1, '+'), (-1, '-')):
            candidate = shift(best, plus, minus, sign, STEP)
            value = attempt(f'{name} {label}{STEP}', candidate)
            if _better(value, best_score):
                best = candidate
                best_score = value

    saved = False
    if best != base:
        confirm = attempt('Prüfung', best)
        again = attempt('Ausgang noch einmal', base)
        reference = again if again is not None else baseline
        if _better(confirm, reference):
            best_score = confirm
            saved = True
        else:
            best = dict(base)
            best_score = reference

    return {
        'heights': best,
        'saved': saved,
        'baseline': baseline,
        'score': best_score,
        'trials': trials,
    }
