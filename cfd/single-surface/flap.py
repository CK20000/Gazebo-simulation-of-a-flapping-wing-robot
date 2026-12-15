#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Build one-cell-thick, body-fitted OpenFOAM v2412 flapping-section cases."""
import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import re
import subprocess
import zipfile

import numpy as np

ROOT = Path(__file__).resolve().parent
SNAPSHOT = ROOT / 'bird3.json'
# All folders are relative to this script, never the source simulator.
GRIDS = {'coarse': 1.0, 'medium': 0.70}
MOCK_STEPS = 96  # retained interface constant; no case is run at setup
CYCLES = 6  # reference trajectories only
MAX_BEATS = 18


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def core_fingerprint(directory):
    digest = hashlib.sha256()
    sources = list(directory.glob('src/*.cpp')) + list(directory.glob('include/ornithopter/*.hpp'))
    for path in sorted(sources, key=lambda p: p.as_posix()):
        digest.update(path.relative_to(directory).as_posix().encode() + b'\0')
        digest.update(path.read_bytes())
    return digest.hexdigest()


def snapshot(v4):
    """Read archived data, not any running process. No simulator outputs/writes."""
    model = v4 / 'ornithopter-v3'
    air_path = model / 'airframes/bird3/airframe.json'
    archive = v4 / 'verification/flight_histories.zip'
    audit = json.loads((v4 / 'verification/engineering_checks.json').read_bytes())
    air = json.loads(air_path.read_bytes())
    if sha(air_path) != audit['airframe_sha256']:
        raise ValueError('Current airframe does not match the archived run; do not mix them.')
    wing = next(s for s in air['surfaces'] if s['name'] == 'left_wing')
    plan = wing['planform']
    twist = wing['twist']
    if (wing['membrane']['enabled'] or wing['unsteady']['enabled'] or
            not air['aero']['wake']['enabled'] or not air['aero']['dynamic_stall'] or
            not air['aero']['pitch_rate_effects'] or twist['up_sign'] != -1 or
            twist['incidence'] or twist['washout'] or wing['strips'] != 12):
        raise ValueError('The model assumptions have changed. Review the adapter first.')

    def read(kind, fields):
        with zipfile.ZipFile(archive) as data:
            with data.open('level/flight_' + kind + '.csv') as f:
                r = csv.DictReader(io.TextIOWrapper(f, encoding='utf-8'))
                return np.array([[float(row[k]) for k in fields] for row in r]).T

    t, crank, beta = read('linkage', ['time_s', 'crank_deg', 'w0_angle_deg'])
    th, speed, aoa, elevator = read('history', ['time_s', 'airspeed_mps',
                                              'angle_of_attack_deg', 'elevator_command_deg'])
    # Find complete crank revolutions in the final 5 s, retaining rate ripple
    # *within* each beat by fitting in normalized elapsed time, not crank angle.
    mask = t >= 25.0
    turns = np.unwrap(np.deg2rad(crank[mask])) / (2 * np.pi)
    if not np.all(np.diff(turns) > 0):
        raise ValueError('Crank reversal: split data into forward cycles first.')
    zero = np.interp(np.arange(np.ceil(turns[0]), np.floor(turns[-1]) + 1), turns, t[mask])
    n = len(zero) - 1
    if n < 12:
        raise ValueError('Not enough complete cycles for the fit.')
    selected = (t >= zero[0]) & (t < zero[-1])
    history = (th >= zero[0]) & (th < zero[-1])
    phase = np.interp(t[selected], zero, np.arange(n + 1)) * (2 * np.pi)
    basis = [np.ones_like(phase)]
    for harmonic in range(1, 7):
        basis.extend([np.cos(harmonic * phase), np.sin(harmonic * phase)])
    measured = np.deg2rad(beta[selected])
    coefs = np.linalg.lstsq(np.stack(basis, axis=1), measured, rcond=None)[0]
    fit = np.dot(coefs, np.stack(basis))
    # Reproduce the eight midpoint samples per strip from buildSurfaceGeometry.
    stations = np.asarray(plan['stations'])
    sections = []
    for index in (4, 8, 10):
        eta = (index + 0.5) / wing['strips']
        sub = (index + (np.arange(8) + 0.5) / 8) / wing['strips']
        chord = np.interp(sub, stations[:, 0], stations[:, 1]).mean()
        sections.append(dict(name=f's{index+1:02d}', strip_index=index, eta=eta,
                             radius_m=eta * plan['span_length'], chord_m=float(chord)))
    return dict(
        source='bird3 A3, archived assisted level flight, left wing, not a flight test',
        airframe_sha256=sha(air_path), histories_sha256=sha(archive),
        core_sha256=core_fingerprint(model / 'core'), complete_beats=n,
        interval_s=[float(zero[0]), float(zero[-1])],
        frequency_hz=float(n / (zero[-1] - zero[0])),
        speed_mps=float(speed[history].mean()), alpha_deg=float(aoa[history].mean()),
        elevator_deg=float(elevator[history].mean()),
        beta_fit_rms_deg=float(np.rad2deg(np.mean((fit - measured)**2)**0.5)),
        beta_mean_cos_sin_rad=coefs.tolist(),
        rho_kg_m3=air['aero']['air_density'], assumed_nu_m2_s=1.46e-5,
        span_m=plan['span_length'], root_normal_m=plan['root'][1],
        camber=wing['section']['built_in_camber'],
        gain_s=twist['rate_gain'], exponent=twist['span_exponent'],
        limit_rad=twist['max_dynamic_twist'], sections=sections)


def motion(d, phase):
    """Fourier reconstruction. Phase is in turns, derivatives are in SI."""
    coeff = d['beta_mean_cos_sin_rad']
    omega = 2 * np.pi * d['frequency_hz']
    angle = np.full_like(np.asarray(phase, dtype=float), coeff[0])
    rate = np.zeros_like(angle)
    accel = np.zeros_like(angle)
    for j in range(1, 1 + (len(coeff) - 1) // 2):
        a, b = coeff[2*j-1:2*j+1]
        arg = np.asarray(phase) * (2 * np.pi * j)
        term = a * np.cos(arg) + b * np.sin(arg)
        angle += term
        rate += (j * omega) * (b * np.cos(arg) - a * np.sin(arg))
        accel -= (j * omega)**2 * term
    return angle, rate, accel


def kinematics(d, section, phase):
    beta, rate, accel = motion(d, phase)
    r = section['radius_m']
    z = d['root_normal_m']
    h = r * np.sin(beta) + z * np.cos(beta)
    dh = (r * np.cos(beta) - z * np.sin(beta)) * rate
    ddh = (r * np.cos(beta) - z * np.sin(beta)) * accel - h * rate**2
    gain = d['gain_s'] * section['eta']**d['exponent']
    pitch = np.clip(gain * rate, -d['limit_rad'], d['limit_rad'])
    dpitch = np.where(abs(gain * rate) < d['limit_rad'], gain * accel, 0.0)
    return h, dh, ddh, pitch, dpitch


def summary(d, section):
    phase = np.arange(4096) / 4096
    h, dh, _, pitch, dpitch = kinematics(d, section, phase)
    chord = section['chord_m']
    speed = d['speed_mps']
    alpha = math.radians(d['alpha_deg'])
    # Fluid velocity relative to the uninduced three-quarter-chord point.
    vx = speed * np.cos(alpha) + 0.75 * chord * dpitch * np.sin(pitch)
    vy = speed * np.sin(alpha) - dh + 0.75 * chord * dpitch * np.cos(pitch)
    re = np.hypot(vx, vy) * chord / d['assumed_nu_m2_s']
    eff = pitch + np.arctan2(vy, vx)
    return dict(Re=speed * chord / d['assumed_nu_m2_s'],
                Re75_min=re.min(), Re75_max=re.max(),
                k=np.pi * d['frequency_hz'] * chord / speed,
                h_semi_m=np.ptp(h) / 2, h_semi_c=np.ptp(h) / (2 * chord),
                pitch_min_deg=np.degrees(pitch.min()), pitch_max_deg=np.degrees(pitch.max()),
                alpha75_min_deg=np.degrees(eff.min()), alpha75_max_deg=np.degrees(eff.max()))


def foam_header(name, kind='dictionary', location=None):
    where = '' if not location else f'    location "{location}";\n'
    return ('FoamFile\n{\n    version 2.0;\n    format ascii;\n'
            f'    class {kind};\n{where}    object {name};\n}}\n\n')


def put(path, content):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content, encoding='utf8', newline='\n')




def cases_dir(name):
    return ROOT / 'cases' / name
