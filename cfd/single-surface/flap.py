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

import numpy as np

ROOT = Path(__file__).resolve().parent / 'work'
SNAPSHOT = ROOT / 'bird3.json'
# All folders are relative to this script, never the source simulator.
GRIDS = {'coarse': 1.0, 'medium': 0.70}
MAX_BEATS = 18


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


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
