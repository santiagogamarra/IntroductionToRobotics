#!/usr/bin/env python3
"""Inverse kinematics for the 4R cup holder arm with an upright cup.

Model P1, master specification v0.5: h=.120, LA=.250, LB=.200, LT=.080,
d3=+.012 m. Calculations use metres and radians. Results are reported in degrees.
Requires Python 3 and NumPy. The geometric solver omits joint-limit and collision checks.

Examples:
    python 03_Inverse_Kinematics_Cup_Holder.py
    python 03_Inverse_Kinematics_Cup_Holder.py --target 0.2 -0.012 0.25
    python 03_Inverse_Kinematics_Cup_Holder.py --output-json results.json
"""

import argparse
import json
from math import atan2, cos, hypot, pi, sin, sqrt
from pathlib import Path

import numpy as np

H, LA, LB, LT, D3 = 0.120, 0.250, 0.200, 0.080, 0.012
LENGTH_TOL = 1e-12  # m
COS_TOL = 1e-12  # dimensionless tolerance for rounding in D
P_REFERENCE = np.array([
    0.40263365228181075, 0.21860424106915455, 0.1633941090877615
])
# Adopted operating limits for the theoretical design, not measured hard stops.
THEORETICAL_LIMITS_DEG = np.array([
    [-90.0, 90.0], [0.0, 110.0], [-120.0, 0.0], [-90.0, 90.0]
])
TRANSFER_TARGETS_M = {
    'A': np.array([0.350, -0.150, 0.200]),
    'B': np.array([0.250, 0.250, 0.200]),
}


def principal(angle):
    return (angle + pi) % (2 * pi) - pi


def modified_dh(a, alpha, d, theta):
    """Rx(alpha) Tx(a) Rz(theta) Tz(d), using Craig's convention."""
    c, s, ca, sa = cos(theta), sin(theta), cos(alpha), sin(alpha)
    return np.array([
        [c, -s, 0.0, a],
        [ca*s, ca*c, -sa, -d*sa],
        [sa*s, sa*c, ca, d*ca],
        [0.0, 0.0, 0.0, 1.0],
    ])


def forward_dh(q):
    """Compute forward kinematics independently using modified DH matrices."""
    transform = np.eye(4)
    transform[2, 3] = H
    for a, alpha, d, theta in zip(
        [0.0, 0.0, LA, LB], [0.0, pi/2, 0.0, 0.0],
        [0.0, 0.0, D3, 0.0], q
    ):
        transform = transform @ modified_dh(a, alpha, d, theta)
    tool = np.array([
        [1.0, 0.0, 0.0, LT], [0.0, 0.0, 1.0, 0.0],
        [0.0, -1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0],
    ])
    return transform @ tool


def forward_closed(q):
    q1, q2, q3, q4 = q
    beta = q2 + q3 + q4
    u = LA*cos(q2) + LB*cos(q2+q3) + LT*cos(beta)
    v = LA*sin(q2) + LB*sin(q2+q3) + LT*sin(beta)
    return np.array([u*cos(q1)+D3*sin(q1),
                     u*sin(q1)-D3*cos(q1), H+v])


def inverse_upright(target):
    """Return solutions and rejected branches for a target position and an upright cup.

    TCP yaw is free. This geometric solver permits unrestricted joint angles.
    q1 and q2 are wrapped to [-pi, pi). q4 is left as -(q2+q3) to preserve beta = 0.
    """
    p = np.asarray(target, dtype=float)
    if p.shape != (3,) or not np.all(np.isfinite(p)):
        raise ValueError('The target must contain three finite coordinates.')
    x, y, z = map(float, p)
    r = hypot(x, y)
    result = {'target_m': p.tolist(), 'r_m': r,
              'solutions': [], 'branches': []}
    if r < abs(D3) - LENGTH_TOL:
        result['reason'] = 'The horizontal radius is smaller than |d3|.'
        return result
    if abs(r-abs(D3)) <= LENGTH_TOL:
        u_values = [0.0]
    else:
        u_abs = sqrt(max(0.0, r*r-D3*D3))
        u_values = [u_abs, -u_abs]
    for u in u_values:
        w, v = u-LT, z-H
        rho = hypot(w, v)
        raw_D = (w*w+v*v-LA*LA-LB*LB)/(2*LA*LB)
        q1 = principal(atan2(y, x)+atan2(D3, u))
        branch = {'u_m': u, 'w_m': w, 'v_m': v, 'rho_m': rho,
                  'D_raw': raw_D, 'q1_deg': float(np.degrees(q1)),
                  'reachable': abs(raw_D) <= 1+COS_TOL}
        result['branches'].append(branch)
        if not branch['reachable']:
            continue
        D = float(np.clip(raw_D, -1.0, 1.0))
        # Exact boundaries may differ by a few floating-point ulps.
        if abs(abs(D)-1.0) <= 2e-14:
            D = 1.0 if D >= 0 else -1.0
        s_abs = sqrt(max(0.0, 1-D*D))
        signs = [s_abs, -s_abs] if s_abs > 0 else [0.0]
        for s3 in signs:
            q3 = atan2(s3, D)
            q2 = principal(atan2(v, w)-atan2(LB*s3, LA+LB*D))
            q4 = -(q2+q3)
            q = np.array([q1, q2, q3, q4])
            if any(np.max(np.abs((q-np.array(old['q_rad'])+pi) %
                                (2*pi)-pi)) < 1e-9
                   for old in result['solutions']):
                continue
            T = forward_dh(q)
            result['solutions'].append({
                'u_m': u, 'q_rad': q.tolist(),
                'q_deg': np.degrees(q).tolist(),
                'tcp_check_m': T[:3, 3].tolist(),
                'position_error_m': float(np.linalg.norm(T[:3, 3]-p)),
                'cup_axis_error': float(np.linalg.norm(T[:3, 2]-[0,0,1])),
                'beta_rad': float(q2+q3+q4),
            })
    return result


def verify(n=5000, seed=20261126):
    rng = np.random.default_rng(seed)
    failures = 0
    total_solutions = 0
    max_pos = max_axis = max_fk = 0.0
    counts = {}
    for _ in range(n):
        q = rng.uniform(-pi, pi, 4)
        q[3] = -(q[1]+q[2])
        p = forward_closed(q)
        max_fk = max(max_fk, float(np.linalg.norm(forward_dh(q)[:3,3]-p)))
        sols = inverse_upright(p)['solutions']
        counts[len(sols)] = counts.get(len(sols), 0)+1
        recovered = any(np.max(np.abs((np.array(s['q_rad'])-q+pi) %
                                     (2*pi)-pi)) < 1e-6 for s in sols)
        failures += int(not recovered)
        for s in sols:
            total_solutions += 1
            max_pos = max(max_pos, s['position_error_m'])
            max_axis = max(max_axis, s['cup_axis_error'])
    cases = [
        ('Reference', P_REFERENCE, 2),
        ('Four solutions', [0.2, -D3, 0.25], 4),
        ('Extended', [0.53, -D3, H], 1),
        ('Folded with other branches', [0.13, -D3, H], 3),
        ('Boundary at u = 0', [0.0, -D3, 0.35], 2),
        ('Infeasible radius', [0.0, 0.0, 0.25], 0),
        ('Out of reach', [0.6, -D3, H], 0),
    ]
    boundary_tests = []
    for label, p, expected in cases:
        out = inverse_upright(p)
        passed = len(out['solutions']) == expected and all(
            s['position_error_m'] < 1e-10 and s['cup_axis_error'] < 1e-10
            for s in out['solutions'])
        failures += int(not passed)
        boundary_tests.append({'case': label, 'target_m': list(p),
                               'expected_solutions': expected,
                               'found_solutions': len(out['solutions']),
                               'passed': passed})
    summary = {'seed': seed, 'random_configurations': n,
               'candidate_solutions_checked': total_solutions,
               'solution_count_distribution': counts,
               'max_position_error_m': max_pos,
               'max_cup_axis_vector_error': max_axis,
               'max_closed_vs_dh_error_m': max_fk,
               'failures': failures, 'boundary_tests': boundary_tests}
    if failures or max_pos >= 1e-10 or max_axis >= 1e-10:
        raise AssertionError(summary)
    return summary


def apply_theoretical_limits(solution):
    """Fit full-turn equivalents into the adopted design limits, if possible."""
    adjusted = []
    for value, (lower, upper) in zip(solution['q_deg'], THEORETICAL_LIMITS_DEG):
        equivalents = [value + 360*k for k in range(-2, 3)
                       if lower-1e-8 <= value+360*k <= upper+1e-8]
        if not equivalents:
            return None
        adjusted.append(min(equivalents, key=lambda q: abs(q-value)))
    return np.array(adjusted)


def solve_adopted_transfer():
    """Solve endpoints only; path generation and continuity belong to Chapter 06."""
    result = {'limits_deg': THEORETICAL_LIMITS_DEG.tolist(), 'endpoints': {}}
    for name, target in TRANSFER_TARGETS_M.items():
        raw = inverse_upright(target)
        valid = []
        for solution in raw['solutions']:
            q_deg = apply_theoretical_limits(solution)
            if q_deg is not None:
                checked = forward_dh(np.radians(q_deg))
                valid.append({
                    'q_deg': q_deg.tolist(),
                    'position_error_m': float(np.linalg.norm(checked[:3,3]-target)),
                    'cup_axis_error': float(np.linalg.norm(checked[:3,2]-[0,0,1])),
                    'u_m': solution['u_m'],
                })
        if len(valid) != 1:
            raise AssertionError(f'{name}: expected one admissible endpoint solution')
        result['endpoints'][name] = {
            'target_m': target.tolist(),
            'unrestricted_solution_count': len(raw['solutions']),
            'admissible_solution_count': len(valid), 'selected': valid[0],
        }
    result['joint_change_deg'] = (
        np.array(result['endpoints']['B']['selected']['q_deg']) -
        result['endpoints']['A']['selected']['q_deg']).tolist()
    result['endpoint_distance_m'] = float(np.linalg.norm(
        TRANSFER_TARGETS_M['B']-TRANSFER_TARGETS_M['A']))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target', type=float, nargs=3, metavar=('X','Y','Z'))
    parser.add_argument('--output-json', type=Path)
    args = parser.parse_args()
    target = P_REFERENCE if args.target is None else args.target
    out = inverse_upright(target)
    data = {'parameters_m': {'h':H,'LA':LA,'LB':LB,'LT':LT,'d3':D3},
            'example': out,
            'four_solution_example': inverse_upright([.2,-D3,.25]),
            'adopted_transfer': solve_adopted_transfer(),
            'verification': verify()}
    print('Target in metres:', out['target_m'])
    for i, s in enumerate(out['solutions'], 1):
        print(f'Solution {i} in degrees:', np.round(s['q_deg'], 9).tolist())
        print('  Position error (m):', s['position_error_m'])
    if not out['solutions']:
        print('No geometric solution.')
    print('Verification:', data['verification'])
    print('Adopted theoretical transfer:', data['adopted_transfer'])
    if args.output_json:
        args.output_json.write_text(json.dumps(data, ensure_ascii=False,
                                             indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
