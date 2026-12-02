"""Arm strain gauges: calibration file, volts -> kg, and weigh checks.

No ROS here (unit-tested); `roxey cal strain` and `roxey weigh` use it.

Signal path: BF350-3AA gauge -> amplifier module (5 V supply, zero ~2.66 V,
swings to ~5 V) -> 10k/20k divider (x0.667) -> drivetrain Teensy pin
(front 26, rear 27). The Teensy sends PIN volts (STRAIN telemetry ->
/rover/<arm>_arm/strain/pin_voltage[_sd]); everything else is here:

  sensor_v = pin_v * divider_ratio
  kg       = (sensor_v - tare_v) / slope_v_per_kg

The tare (empty reading) drifts with temperature and gauge creep, so take a
fresh one before each dig (`roxey cal strain <arm>`). The slope comes from
known masses hung at the drum axle (`roxey cal strain <arm> --mass KG`), fit
through zero on (sensor_v - tare_v) vs kg. Readings are only comparable at the
same arm angle, so tare, calibration and weighing all happen at
weigh_angle_deg with the drums stopped.
"""

import datetime
import math
import os

import yaml

DATA_DIR = os.path.expanduser(os.environ.get('ROXEY_DATA_DIR', '~/roxey_data'))
CAL_PATH = os.path.join(DATA_DIR, 'strain_cal.yaml')
WEIGH_LOG_PATH = os.path.join(DATA_DIR, 'runs', 'weigh_log.csv')

ARMS = ('front', 'rear')
SHOULDER_JOINTS = {'front': 'front_shoulder_rev', 'rear': 'back_shoulder_rev'}
DRUM_JOINTS = {'front': ('front_left_drum_rev', 'front_right_drum_rev'),
               'rear': ('back_left_drum_rev', 'back_right_drum_rev')}

# Teensy 4.1 analog input range is 0-3.3 V (PJRC spec). Readings this close to
# either end may be clipped.
PIN_V_MIN = 0.05
PIN_V_MAX = 3.25

SETTINGS_DEFAULTS = {
    # Sensor V per pin V: 10k top / 20k bottom divider, nominal (inherited
    # from the existing build). Measure and update: module signal V / pin V.
    'divider_ratio': 1.5,
    # Arm angle for tare, calibration and weighing (deg, joint frame), and
    # how far off it may be. Estimates; tighten once repeatability is known.
    'weigh_angle_deg': 0.0,
    'angle_tol_deg': 1.0,
    # Drum joint speed below this counts as stopped (rad/s).
    'drum_stopped_rad_s': 0.01,
    # Averaging window, and max spread (std dev, sensor V) of the 10 Hz means
    # inside it for the reading to count as settled. Estimate; set from the
    # empty-arm noise floor (repeat `roxey weigh` with nothing in the drum).
    'measure_s': 3.0,
    'settle_sd_v': 0.010,
}


class StrainError(Exception):
    pass


def default_cal():
    return {'settings': dict(SETTINGS_DEFAULTS),
            'arms': {a: {'tare_v': None, 'tare_time': None, 'points': [],
                         'slope_v_per_kg': None} for a in ARMS}}


def load_cal(path=CAL_PATH):
    cal = default_cal()
    if os.path.exists(path):
        with open(path, encoding='utf-8') as f:
            saved = yaml.safe_load(f) or {}
        cal['settings'].update(saved.get('settings') or {})
        for arm in ARMS:
            cal['arms'][arm].update((saved.get('arms') or {}).get(arm) or {})
    return cal


def save_cal(cal, path=CAL_PATH):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        f.write('# Arm strain gauge calibration. Written by roxey cal strain;\n'
                '# settings may be edited by hand. kg = (sensor_v - tare_v) / slope_v_per_kg\n')
        yaml.safe_dump(cal, f, sort_keys=False)
    os.replace(tmp, path)


def now_iso():
    return datetime.datetime.now().isoformat(timespec='seconds')


def fit_slope(points):
    """Least-squares slope through zero of delta_v vs mass_kg (sensor V / kg)."""
    sxx = sum(p['mass_kg'] ** 2 for p in points)
    if sxx <= 0:
        return None
    return sum(p['mass_kg'] * p['delta_v'] for p in points) / sxx


def set_tare(cal, arm, sensor_v):
    cal['arms'][arm]['tare_v'] = round(float(sensor_v), 5)
    cal['arms'][arm]['tare_time'] = now_iso()


def add_point(cal, arm, mass_kg, sensor_v):
    """Add a known-mass point against the current tare; refit the slope."""
    a = cal['arms'][arm]
    if a['tare_v'] is None:
        raise StrainError(f'{arm} arm has no tare yet: run roxey cal strain {arm} (empty drum) first')
    if not mass_kg > 0:
        raise StrainError('mass must be > 0 kg')
    a['points'].append({'mass_kg': float(mass_kg),
                        'delta_v': round(float(sensor_v) - a['tare_v'], 5),
                        'time': now_iso()})
    a['slope_v_per_kg'] = fit_slope(a['points'])
    return a['slope_v_per_kg']


def clear_points(cal, arm):
    cal['arms'][arm]['points'] = []
    cal['arms'][arm]['slope_v_per_kg'] = None


def to_sensor_v(cal, pin_v):
    return pin_v * cal['settings']['divider_ratio']


def to_kg(cal, arm, sensor_v):
    a = cal['arms'][arm]
    if a['tare_v'] is None:
        raise StrainError(f'{arm} arm has no tare: run roxey cal strain {arm} (empty drum)')
    if not a['slope_v_per_kg']:
        raise StrainError(f'{arm} arm has no slope: run roxey cal strain {arm} --mass KG '
                          'with a known mass at the drum axle')
    return (sensor_v - a['tare_v']) / a['slope_v_per_kg']


def mean_sd(values):
    if not values:
        return math.nan, math.nan
    m = sum(values) / len(values)
    return m, math.sqrt(sum((v - m) ** 2 for v in values) / len(values))


def check_conditions(cal, angle_deg, drum_rad_s, pin_v_means):
    """Problems that make a reading invalid (empty list = OK).

    angle_deg: shoulder angle or None if unknown; drum_rad_s: list of drum
    joint speeds (may be empty if unknown); pin_v_means: the 10 Hz means.
    """
    s = cal['settings']
    problems = []
    if angle_deg is None:
        problems.append('arm angle unknown (no /joint_states)')
    elif abs(angle_deg - s['weigh_angle_deg']) > s['angle_tol_deg']:
        problems.append(f'arm at {angle_deg:.2f} deg, needs {s["weigh_angle_deg"]:g} '
                        f'+/- {s["angle_tol_deg"]:g} deg')
    if not drum_rad_s:
        problems.append('drum speed unknown (no /joint_states)')
    elif any(abs(v) > s['drum_stopped_rad_s'] for v in drum_rad_s):
        problems.append('drums are turning: stop them first')
    if len(pin_v_means) < 5:
        problems.append(f'only {len(pin_v_means)} strain readings (is the drivetrain Teensy '
                        'reflashed and the gauge wired?)')
        return problems
    lo, hi = min(pin_v_means), max(pin_v_means)
    if lo < PIN_V_MIN or hi > PIN_V_MAX:
        problems.append(f'pin voltage {lo:.3f}-{hi:.3f} V is at the ADC limit (clipped): '
                        're-zero the module pot or check wiring')
    _, spread = mean_sd([to_sensor_v(cal, v) for v in pin_v_means])
    if spread > s['settle_sd_v']:
        problems.append(f'not settled: reading spread {spread * 1000:.1f} mV > '
                        f'{s["settle_sd_v"] * 1000:.1f} mV (arm or rover still moving?)')
    return problems


WEIGH_LOG_FIELDS = ('time', 'arm', 'mass_kg', 'sensor_v', 'tare_v', 'delta_v',
                    'slope_v_per_kg', 'tare_time', 'angle_deg', 'spread_mv', 'noise_mv', 'tag')


def weigh_log_row(cal, arm, sensor_v, kg, angle_deg, spread_v, noise_v, tag=''):
    a = cal['arms'][arm]
    return {'time': now_iso(), 'arm': arm, 'mass_kg': f'{kg:.3f}', 'sensor_v': f'{sensor_v:.5f}',
            'tare_v': f'{a["tare_v"]:.5f}', 'delta_v': f'{sensor_v - a["tare_v"]:.5f}',
            'slope_v_per_kg': f'{a["slope_v_per_kg"]:.6f}', 'tare_time': a['tare_time'],
            'angle_deg': f'{angle_deg:.2f}', 'spread_mv': f'{spread_v * 1000:.2f}',
            'noise_mv': f'{noise_v * 1000:.2f}', 'tag': tag}
