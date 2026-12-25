"""Simulate the 3D Lab caster cases: driven wheels at the rear, one passive caster at the front.

The V1 physics core only accepts a caster behind the drive axle. Turning that robot by half a
turn gives the same mechanics with the caster in front, so the core runs unchanged and
`to_front_caster` converts its records. Values are illustrative and are not measurements of a robot.
Run with an environment that has NumPy: python scripts/build_caster_cases.py
"""
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path
import hashlib
import json
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'caster-physics-python-v2'))
import twin  # noqa: E402

DATA = ROOT / 'site/scenes/data'
FIELDS = ['t', 'x', 'y', 'zAxle', 'yaw', 'caster', 'wheelL', 'wheelR', 'wheelCaster', 'speed', 'pitch', 'roll']
PIVOT_M, COM_M, RAMP_S = .40, .11, .35
FRICTION = {'low': (.006, .004), 'nominal': (.02, .008), 'high': (.06, .015)}
MASS_KG, YAW_INERTIA = 30., 1.1


def parameters(friction):
    base = twin.load_parameters()
    coulomb, viscous = FRICTION[friction]
    result = replace(
        base,
        geometry=replace(base.geometry, caster_pivot_m=(-PIVOT_M, 0., .1)),
        dynamics=replace(base.dynamics, body_com_m=(-COM_M, 0., .12), body_lumped_mass_kg=MASS_KG,
                         body_yaw_inertia_kgm2=YAW_INERTIA, swivel_bearing_coulomb_Nm=coulomb,
                         swivel_bearing_viscous_NmspRad=viscous))
    twin.validate_parameters(result)
    return result


def command_at(schedule, t):
    """Body speed and turn rate with short linear ramps between the listed steps."""
    before = (0., 0.)
    for start, speed, rate in schedule:
        if t < start:
            break
        blend = min(1., (t - start) / RAMP_S)
        now = tuple(a + (b - a) * blend for a, b in zip(before, (speed, rate)))
        if blend < 1:
            return now
        before = (speed, rate)
    return before


class WheelServo:
    """Wheel speed loop only. Nothing corrects the heading, so the caster's push stays visible."""
    limit_Nm = 3.

    def __init__(self, params, schedule):
        self.p, self.schedule, self.integral = params, schedule, np.zeros(2)

    def __call__(self, t, state):
        g = self.p.geometry
        speed, rate = command_at(self.schedule, t)
        # The core sees the robot from behind: speed changes sign, turn rate does not.
        target = (np.array([-1, 1]) * g.drive_track_m * rate / 2 - speed) / g.drive_radius_m
        error = target - [state.left_wheel_rate_radps, state.right_wheel_rate_radps]
        self.integral = np.clip(self.integral + 6. * error * self.p.dynamics.command_sample_dt_s, -self.limit_Nm, self.limit_Nm)
        return twin.Torques(*np.clip(1.2 * error + self.integral, -self.limit_Nm, self.limit_Nm))


def simulate(schedule, end, friction, start_angle, step_scale=1.):
    params = parameters(friction)
    params = replace(params, dynamics=replace(params.dynamics, solver_step_s=params.dynamics.solver_step_s * step_scale))
    # Core angle 0 trails towards the drive axle's rear; in the front layout that is half a turn.
    start = replace(twin.State.at_rest(params), caster_angle_relative_rad=start_angle - np.pi)
    return twin.integrate(params, end, start, WheelServo(params, schedule))


def to_front_caster(records):
    """Turn the core's rear-caster robot by half a turn, so its caster leads."""
    col = lambda name: np.array([row[name] for row in records])
    t, dt = col('time_s'), np.diff(col('time_s'), prepend=0)
    turned = lambda name: -np.cumsum(col(name) * dt)
    zero = np.zeros(len(t))
    return np.column_stack([
        t, -col('x_m'), -col('y_m'), zero + .075, col('yaw_rad'), col('caster_angle_body_rad') + np.pi,
        turned('right_wheel_rate_radps'), turned('left_wheel_rate_radps'), np.cumsum(col('caster_roll_rate_radps') * dt),
        -col('body_long_velocity_mps'), zero, zero])


# The last part of each approach carries a slight steering correction, as a docking robot would.
# It leaves the caster a few degrees off centre; a perfectly straight stop would leave it balanced.
REVERSAL = [(.4, .3, 0), (2.6, .3, .1), (3.8, 0, 0), (4.6, -.3, 0), (8.0, -.3, .1), (9.2, 0, 0), (10.0, .3, 0), (13.6, 0, 0)]
PIVOT = [(.4, .3, 0), (2.6, 0, 0), (3.2, 0, .8), (5.0, 0, 0), (5.6, .3, 0), (9.0, 0, 0)]
CURVE = [(.4, .3, .35), (4.0, 0, 0), (4.8, -.3, -.35), (8.6, 0, 0)]
CASES = {
    'C01': (REVERSAL, 14.6, [('Nominal swivel friction', 'nominal', .12), ('Low swivel friction', 'low', .12), ('High swivel friction', 'high', .12)]),
    'C02': (PIVOT, 10., [('Nominal swivel friction', 'nominal', .05)]),
    'C03': (CURVE, 9.6, [('Nominal swivel friction', 'nominal', .05)]),
}


def swings(samples, schedule):
    """After each start: caster travel, distance to the middle of the swing, and heading change."""
    legs = []
    for i, (start, speed, rate) in enumerate(schedule):
        if not speed or (i and schedule[i - 1][1]):
            continue
        end = next(step[0] for step in schedule[i + 1:] if not step[1])
        leg = samples[(samples[:, 0] >= start) & (samples[:, 0] <= end)]
        moved = np.degrees(leg[:, 5] - leg[0, 5])
        travel = np.cumsum(np.hypot(*np.diff(leg[:, 1:3], axis=0, prepend=leg[:1, 1:3]).T))
        half = travel[np.argmax(abs(moved) >= 90)] if abs(moved).max() >= 90 else float('nan')
        legs.append((start, moved[-1], half, np.degrees(leg[-1, 4] - leg[0, 4]) - np.degrees(commanded_turn(schedule, start, end))))
    return legs


def commanded_turn(schedule, start, end):
    times = np.arange(start, end, .01)
    return sum(command_at(schedule, t)[1] for t in times) * .01


TEXT = {
    'C01': ('Caster swing after a reversal', 'When the robot changes direction, the caster is suddenly on the wrong side of its pivot. It swings round by almost half a turn and pushes the robot off its line on the way. Compare three levels of swivel friction.',
            'Straight approach with a slight steering correction, stop, straight reverse, stop, straight forward.'),
    'C02': ('Turning in place, then driving off', 'Turning in place leaves the caster sideways. It lines up during the first part of the next straight, and the heading drifts while it does.',
            'Short straight, turn in place, straight.'),
    'C03': ('Reversing out of a curve', 'The caster is already angled when the robot stops in a curve, so the swing starts from there when it reverses.',
            'Forward curve, stop, reverse along the same curve.'),
}


def publish(jobs, results):
    cases = {}
    for (code, (name, _, angle), schedule, end), (s, _) in zip(jobs, results):
        rows = [[round(float(v), 6) for v in row] for row in s[::4]]
        events = [[start, 'forward_command' if speed > 0 else 'reverse_command' if speed < 0 else 'turn_command' if rate else 'stop_command', None]
                  for i, (start, speed, rate) in enumerate(schedule) if not (speed and i and schedule[i - 1][1])]
        for start, moved, *_ in swings(s, schedule):
            if abs(moved) > 90:
                after = s[s[:, 0] >= start]
                events.append([round(float(after[np.argmax(abs(after[:, 5] - after[0, 5]) >= np.pi / 2), 0]), 2), 'caster_half_swing', None])
        cases.setdefault(code, []).append({
            'name': name, 'environment': 'Python simulation', 'basis': 'Simulated axle pose', 'end': rows[-1][0],
            'sourceSha256': hashlib.sha256(json.dumps(rows).encode()).hexdigest(), 'sourceSamples': len(s),
            'jointSignals': ['caster', 'wheel_rate'], 'measurement': '', 'samples': rows, 'events': sorted(events), 'qr': [],
            'setup': {'layout': 'front', 'pivot': PIVOT_M, 'boxes': [], 'markers': [], 'camera': [.42, 0, .235], 'cameraYaw': 0,
                      'profile': [], 'profileWidth': [-.5, .5], 'surface': '', 'border': None, 'targets': [], 'payload': 0,
                      'fixtureProvenance': 'scripts/build_caster_cases.py', 'actor': [],
                      'fixtureNote': 'Physics-based, with illustrative dimensions and friction. Not checked against a measured caster angle.'}, 'media': None})
    index_path = DATA / 'index.json'
    index = json.loads(index_path.read_text())
    index['cases'] = [case for case in index['cases'] if case['id'] not in cases]
    entries = []
    for code, tracks in cases.items():
        title, note, scenario = TEXT[code]
        meta = {'id': code, 'title': title, 'titleEn': title, 'noteEn': note, 'environment': 'Python simulation', 'scenario': scenario,
                'acceptance': 'Behaviour study without a pass limit.', 'archive': [], 'variants': len(tracks)}
        entries.append(meta)
        (DATA / f'{code}.json').write_text(json.dumps({'meta': meta, 'fields': FIELDS, 'tracks': tracks}, separators=(',', ':')))
    index['cases'] = entries + index['cases']
    index_path.write_text(json.dumps(index, ensure_ascii=False, separators=(',', ':')))


def run_job(job):
    _, (_, friction, angle), schedule, end = job
    records = simulate(schedule, end, friction, angle)
    return to_front_caster(records), max(abs(row['energy_balance_error_J']) for row in records)


if __name__ == '__main__':
    twin.verify_v1()
    jobs = [(code, run, schedule, end) for code, (schedule, end, runs) in CASES.items() for run in runs]
    with ProcessPoolExecutor(4) as pool:
        results = list(pool.map(run_job, jobs))
    publish(jobs, results)
    for (code, (name, *_), schedule, _), (s, energy) in zip(jobs, results):
        print(code, name, 'end', s[-1, 1:3].round(3), 'yaw', np.degrees(s[-1, 4]).round(2), 'energy error J', round(energy, 5))
        for leg in swings(s, schedule):
            print('   start %.1f s: caster turned %.0f deg, halfway after %.2f m, heading off command by %.2f deg' % leg)
