#!/usr/bin/env python3
"""Chapter 04: Cup Holder 4R Jacobian, upright task and CAD gravity statics.

Model: master specification 0.10; geometry and joint conventions unchanged.
Lengths in metres; joint angles and rates in radians and rad/s.
Wrenches are external forces/moments ON the robot, expressed in base {0},
with moments taken about the TCP. Actuator holding torques have opposite sign.
Run: python 04_Jacobian_Cup_Holder.py --output-dir chapter04_results
Dependencies: numpy, sympy, matplotlib. No CAD application is required.
CAD masses and COMs are rounded SolidWorks values for three 6061 Alloy pieces.
Wrist includes the holder. The 0.500 kg load includes only cup and contents.
The default load COM is at the TCP; any axial height gives the same upright
gravity torques, but tilted configurations depend on that unknown height.
Reported COM inertia entries are retained as inputs, not dynamic tensors:
their crossproduct convention and dynamic frame transforms remain unresolved.
The numerical checks establish mathematical consistency, not physical accuracy,
motor capability, dynamic response or collision freedom along a trajectory.
"""
from pathlib import Path
import argparse
import json
import numpy as np

H, LA, LB, LT, D3 = 0.120, 0.250, 0.200, 0.080, 0.012
M_LOAD, G_EXAMPLE = 0.500, 9.81  # g is a declared working assumption
LIMITS_DEG = np.array([[-90, 90], [0, 110], [-120, 0], [-90, 90]])
N = np.array([[1., 0, 0], [0, 1., 0], [0, 0, 1.], [0, -1., -1.]])
A = np.array([0.350, -0.150, 0.200])
B = np.array([0.250, 0.250, 0.200])
MODEL_SPECIFICATION = '0.10'
# CAD +Y -> segment +x; CAD +X -> segment -y; CAD +Z -> segment +z.
# These neutral physical segment axes are not the modified-DH axes.
CAD_TO_SEGMENT = np.array([[0., 1., 0.], [-1., 0., 0.], [0., 0., 1.]])
CAD_BODIES = {
    'Upper_Arm': {
        'mass_kg': 0.35963, 'com_part_mm': [0., 125., 0.],
        'volume_mm3': 133194.69, 'joint_origin': 'shoulder',
        'reported_COM_L_g_mm2': {'Lxx': 2381830.34, 'Lyy': 51555.20,
                                'Lzz': 2338906.15, 'Lxy': 0., 'Lxz': 0., 'Lyz': 0.}},
    'Forked_Forearm': {
        'mass_kg': 0.33092, 'com_part_mm': [0., 107.28, 0.],
        'volume_mm3': 122562.83, 'joint_origin': 'elbow',
        'reported_COM_L_g_mm2': {'Lxx': 1481702.04, 'Lyy': 52983.67,
                                'Lzz': 1449331.52, 'Lxy': 0., 'Lxz': 0., 'Lyz': 0.}},
    'Wrist': {
        'mass_kg': 0.17543, 'com_part_mm': [0., 73.09, -0.93],
        'volume_mm3': 64974.89, 'joint_origin': 'wrist', 'includes_holder': True,
        'reported_COM_L_g_mm2': {'Lxx': 192216.63, 'Lyy': 108574.02,
                                'Lzz': 295278.03, 'Lxy': 0., 'Lxz': 0., 'Lyz': -389.02}},
}
BODY_NAMES = tuple(CAD_BODIES) + ('Cup_and_contents',)
M_A, M_B, M_W = (CAD_BODIES[name]['mass_kg'] for name in BODY_NAMES[:3])
C_A, C_B, C_W = (CAD_BODIES[name]['com_part_mm'][1]*1e-3 for name in BODY_NAMES[:3])
Z_W = CAD_BODIES['Wrist']['com_part_mm'][2]*1e-3


def rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1., 0, 0], [0, c, -s], [0, s, c]])


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])


def tf(r=None, p=None):
    t = np.eye(4)
    if r is not None: t[:3, :3] = r
    if p is not None: t[:3, 3] = p
    return t


def skew(a):
    x, y, z = a
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def upright_q(s):
    q1, q2, q3 = np.asarray(s, dtype=float)
    return np.array([q1, q2, q3, -q2-q3])


def fk(q):
    """Closed FK, including d3 and the TCP/cup orientation."""
    q1, q2, q3, q4 = q
    phi, beta = q2+q3, q2+q3+q4
    u = LA*np.cos(q2) + LB*np.cos(phi) + LT*np.cos(beta)
    v = LA*np.sin(q2) + LB*np.sin(phi) + LT*np.sin(beta)
    c, s = np.cos(q1), np.sin(q1)
    p = np.array([u*c+D3*s, u*s-D3*c, H+v])
    # Ry(-beta) = Rx(pi/2) Rz(beta) Rx(-pi/2)
    r = rz(q1) @ rx(np.pi/2) @ rz(beta) @ rx(-np.pi/2)
    return p, r


def mdh(q):
    """Independent Craig modified-DH chain and each physical joint axis."""
    t = tf(p=[0, 0, H])
    axes, origins = [], []
    for alpha, a, d, theta in zip([0, np.pi/2, 0, 0],
                                 [0, 0, LA, LB], [0, 0, D3, 0], q):
        t = t @ tf(r=rx(alpha), p=[a, 0, 0])
        axes.append(t[:3, 2].copy())
        origins.append(t[:3, 3].copy())
        t = t @ tf(r=rz(theta), p=[0, 0, d])
    t = t @ tf(p=[LT, 0, 0]) @ tf(r=rx(-np.pi/2))
    p = t[:3, 3]
    j = np.vstack([np.column_stack([np.cross(a, p-o) for a, o in zip(axes, origins)]),
                   np.column_stack(axes)])
    return t, j, np.array(axes), np.array(origins)


def jacobian(q):
    """6x4 geometric Jacobian [v_TCP; omega_TCP] in base {0}."""
    q1, q2, q3, q4 = q
    phi, beta = q2+q3, q2+q3+q4
    c, s = np.cos(q1), np.sin(q1)
    u = LA*np.cos(q2)+LB*np.cos(phi)+LT*np.cos(beta)
    v = LA*np.sin(q2)+LB*np.sin(phi)+LT*np.sin(beta)
    a3, b3 = LB*np.cos(phi)+LT*np.cos(beta), LB*np.sin(phi)+LT*np.sin(beta)
    jp = np.array([[-u*s+D3*c, -v*c, -b3*c, -LT*np.sin(beta)*c],
                   [u*c+D3*s, -v*s, -b3*s, -LT*np.sin(beta)*s],
                   [0., u, a3, LT*np.cos(beta)]])
    jw = np.array([[0., s, s, s], [0., -c, -c, -c], [1., 0., 0., 0.]])
    return np.vstack([jp, jw])


def reduced_jacobian(s):
    """3x3 POSITION task Jacobian with beta=0 and independent q1,q2,q3."""
    q1, q2, q3 = s
    c, sn = np.cos(q1), np.sin(q1)
    phi = q2+q3
    a, b = LA*np.cos(q2)+LB*np.cos(phi), LA*np.sin(q2)+LB*np.sin(phi)
    x, y, _ = fk(upright_q(s))[0]
    return np.array([[-y, -b*c, -LB*np.sin(phi)*c],
                     [x, -b*sn, -LB*np.sin(phi)*sn],
                     [0., a, LB*np.cos(phi)]])


def ik_adopted(p):
    """Selected u>0, q3<0 branch; this is not a general branch enumerator."""
    x, y, z = np.asarray(p, dtype=float)
    rr = x*x+y*y-D3*D3
    if rr < 0: raise ValueError('Target lies inside the lateral-offset cylinder')
    u = np.sqrt(rr)
    w, v = u-LT, z-H
    d = (w*w+v*v-LA*LA-LB*LB)/(2*LA*LB)
    if abs(d) > 1+1e-12: raise ValueError('Target is outside the selected branch workspace')
    q3 = -np.arccos(np.clip(d, -1, 1))
    q2 = np.arctan2(v, w)-np.arctan2(LB*np.sin(q3), LA+LB*np.cos(q3))
    q1 = np.arctan2(y, x)+np.arctan2(D3, u)
    q = upright_q([q1, q2, q3])
    if np.any(q < np.deg2rad(LIMITS_DEG[:, 0])-1e-12) or np.any(q > np.deg2rad(LIMITS_DEG[:, 1])+1e-12):
        raise ValueError('Selected solution violates the adopted nominal position limits')
    return q


def holding_torques(q, mass=M_LOAD, gravity=G_EXAMPLE, com_cup=(0., 0., 0.)):
    """Payload-only torques, for any known COM vector in the cup/TCP frame.

    Links and holder mass are excluded. COM=(0,0,zC) has zero gravity moment
    about the TCP at beta=0, for ANY zC. Do not infer complete motor sizing.
    """
    p, r = fk(q)
    force = np.array([0., 0., -mass*gravity])
    moment = np.cross(r @ np.asarray(com_cup), force)
    return -jacobian(q).T @ np.r_[force, moment]


def body_com_positions(q, com_cup=(0., 0., 0.)):
    """Closed COM geometry in {0}, using the adopted neutral segment frames.

    Part origins are assigned from the screenshots as in the Chapter 04 Word.
    The elbow offset lies along -y of the rotating arm plane and is retained.
    """
    q1, q2, q3, q4 = q
    phi, beta = q2+q3, q2+q3+q4
    def segment_rotation(angle):
        c, s = np.cos(angle), np.sin(angle)
        return rz(q1) @ np.array([[c, 0., -s], [0., 1., 0.], [s, 0., c]])
    ra, rb, rw = (segment_rotation(angle) for angle in (q2, phi, beta))
    shoulder = np.array([0., 0., H])
    elbow = shoulder + ra @ [LA, 0., 0.] + rz(q1) @ [0., -D3, 0.]
    wrist = elbow + rb @ [LB, 0., 0.]
    positions = []
    for name, origin, rotation in zip(BODY_NAMES[:3], [shoulder, elbow, wrist], [ra, rb, rw]):
        local = CAD_TO_SEGMENT @ (np.array(CAD_BODIES[name]['com_part_mm'])*1e-3)
        positions.append(origin + rotation @ local)
    positions.append(wrist + rw @ (np.array([LT, 0., 0.])+np.asarray(com_cup)))
    return np.array(positions)


def gravity_potential(q, mass=M_LOAD, gravity=G_EXAMPLE, com_cup=(0., 0., 0.)):
    """Full four-coordinate potential energy in joules, before beta=0.

    A requested COM offset describes a rigid load. Liquid motion is excluded.
    """
    q1, q2, q3, q4 = q
    phi, beta = q2+q3, q2+q3+q4
    x_c, y_c, z_c = com_cup
    za = H + C_A*np.sin(q2)
    zb = H + LA*np.sin(q2) + C_B*np.sin(phi)
    zw = H + LA*np.sin(q2) + LB*np.sin(phi) + C_W*np.sin(beta) + Z_W*np.cos(beta)
    zl = H + LA*np.sin(q2) + LB*np.sin(phi) + (LT+x_c)*np.sin(beta) + z_c*np.cos(beta)
    return gravity*(M_A*za + M_B*zb + M_W*zw + mass*zl)


def gravity_torque_contributions(q, mass=M_LOAD, gravity=G_EXAMPLE, com_cup=(0., 0., 0.)):
    """Analytical dV/dq by body, rows in BODY_NAMES order; all four actuators.

    Differentiate unconstrained coordinates first, then evaluate upright poses.
    No inertia convention is needed for gravitational holding torques.
    """
    q1, q2, q3, q4 = q
    phi, beta = q2+q3, q2+q3+q4
    x_c, y_c, z_c = com_cup
    a, b = LA*np.cos(q2), LB*np.cos(phi)
    w = C_W*np.cos(beta)-Z_W*np.sin(beta)
    load = (LT+x_c)*np.cos(beta)-z_c*np.sin(beta)
    return gravity*np.array([
        [0., M_A*C_A*np.cos(q2), 0., 0.],
        [0., M_B*(a+C_B*np.cos(phi)), M_B*C_B*np.cos(phi), 0.],
        [0., M_W*(a+b+w), M_W*(b+w), M_W*w],
        [0., mass*(a+b+load), mass*(b+load), mass*load],
    ])


def complete_holding_torques(q, mass=M_LOAD, gravity=G_EXAMPLE, com_cup=(0., 0., 0.)):
    """Three CAD pieces plus cup and contents; excludes unmodelled components."""
    return gravity_torque_contributions(q, mass, gravity, com_cup).sum(axis=0)


def gravity_torques_from_com_jacobians(q, mass=M_LOAD, gravity=G_EXAMPLE, com_cup=(0., 0., 0.)):
    """Independent modified-DH COM construction and -J_COM.T @ F_g by body."""
    t = tf(p=[0., 0., H])
    axes, origins, positions, active = [], [], [], []
    for index, (alpha, a, d, theta) in enumerate(zip(
            [0., np.pi/2, 0., 0.], [0., 0., LA, LB], [0., 0., D3, 0.], q)):
        t = t @ tf(r=rx(alpha), p=[a, 0., 0.])
        axes.append(t[:3, 2].copy())
        origins.append(t[:3, 3].copy())
        t = t @ tf(r=rz(theta), p=[0., 0., d])
        if index >= 1:
            part = CAD_BODIES[BODY_NAMES[index-1]]
            local = CAD_TO_SEGMENT @ (np.array(part['com_part_mm'])*1e-3)
            positions.append(t[:3, 3] + t[:3, :3] @ rx(-np.pi/2) @ local)
            active.append(index+1)
    t = t @ tf(p=[LT, 0., 0.]) @ tf(r=rx(-np.pi/2))
    positions.append(t[:3, 3] + t[:3, :3] @ np.asarray(com_cup))
    active.append(4)
    contributions = []
    for p, count, body_mass in zip(positions, active, [M_A, M_B, M_W, mass]):
        jp = np.zeros((3, 4))
        for k in range(count):
            jp[:, k] = np.cross(axes[k], p-origins[k])
        contributions.append(-jp.T @ [0., 0., -body_mass*gravity])
    return np.array(contributions), np.array(positions)


def cad_property_records():
    """Raw reported inertia entries and unit conversions, never physical tensors."""
    records = {}
    for name, body in CAD_BODIES.items():
        records[name] = dict(body)
        records[name]['com_segment_m'] = (
            CAD_TO_SEGMENT @ (np.array(body['com_part_mm'])*1e-3)).tolist()
        records[name]['reported_COM_L_kg_m2'] = {
            key: value*1e-9 for key, value in body['reported_COM_L_g_mm2'].items()}
    return {
        'material': '6061 Alloy', 'density_kg_per_m3': 2700.,
        'source': 'Rounded SolidWorks mass-property values transcribed in Chapter 04 Word',
        'origin_assignment': 'Adopted from screenshots; not a new STEP check',
        'CAD_to_neutral_segment_rotation': CAD_TO_SEGMENT.tolist(),
        'inertia_status': 'Raw COM L records only; crossproduct signs and dynamic body transforms pending',
        'g_mm2_to_kg_m2_factor': 1e-9,
        'CAD_pieces_mass_kg': M_A+M_B+M_W,
        'CAD_pieces_plus_max_load_mass_kg': M_A+M_B+M_W+M_LOAD,
        'bodies': records,
    }


def diagnostics(p):
    q = ik_adopted(p)
    j = reduced_jacobian(q[:3])
    sv = np.linalg.svd(j, compute_uv=False)
    tau = holding_torques(q)
    contributions = gravity_torque_contributions(q)
    total = contributions.sum(axis=0)
    return {'target_m': p.tolist(), 'q_deg': np.rad2deg(q).tolist(),
            'J_reduced_m_per_rad': j.tolist(), 'det_m3_per_rad3': float(np.linalg.det(j)),
            'singular_values_m_per_rad': sv.tolist(), 'condition_2': float(sv[0]/sv[-1]),
            'rank_full': int(np.linalg.matrix_rank(jacobian(q), tol=1e-10)),
            'rank_reduced': int(np.linalg.matrix_rank(j, tol=1e-10)),
            'payload_holding_Nm': tau.tolist(),
            # Retained compatibility key: this original entry is payload only.
            'reduced_generalized_holding_Nm': (N.T @ tau).tolist(),
            'payload_reduced_generalized_holding_Nm': (N.T @ tau).tolist(),
            'holding_contributions_Nm': dict(zip(BODY_NAMES, contributions.tolist())),
            'CAD_self_weight_holding_Nm': contributions[:3].sum(axis=0).tolist(),
            'total_holding_Nm': total.tolist(),
            'total_reduced_generalized_holding_Nm': (N.T @ total).tolist()}


def verify(samples=1000, seed=20261126):
    """Independent DH geometry, central differences, potential-energy checks."""
    rng = np.random.default_rng(seed)
    eps = 1e-6
    errors = {k: 0. for k in ['FK_DH_position_m', 'analytic_vs_geometric',
                            'position_FD_m_per_rad', 'angular_FD',
                            'upright_reduction_m_per_rad', 'upright_FD_m_per_rad',
                            'determinant_m3_per_rad3', 'COM_gravity_FD_Nm']}
    for _ in range(samples):
        q = rng.uniform(-np.pi, np.pi, 4)
        j = jacobian(q)
        t, jg, axes, origins = mdh(q)
        p, r = fk(q)
        errors['FK_DH_position_m'] = max(errors['FK_DH_position_m'], np.max(abs(t[:3, 3]-p)))
        errors['analytic_vs_geometric'] = max(errors['analytic_vs_geometric'], np.max(abs(j-jg)))
        fd, fdw = np.zeros((3, 4)), np.zeros((3, 4))
        for k in range(4):
            step = np.eye(4)[k]*eps
            pp, rp = fk(q+step)
            pm, rm = fk(q-step)
            fd[:, k] = (pp-pm)/(2*eps)
            w = ((rp-rm)/(2*eps)) @ r.T
            fdw[:, k] = [w[2, 1], w[0, 2], w[1, 0]]
        errors['position_FD_m_per_rad'] = max(errors['position_FD_m_per_rad'], np.max(abs(fd-j[:3])))
        errors['angular_FD'] = max(errors['angular_FD'], np.max(abs(fdw-j[3:])))
        # Independent check of payload holding torque from potential energy.
        com = rng.uniform(-.06, .06, 3)
        tau = holding_torques(q, com_cup=com)
        energy_fd = np.zeros(4)
        for k in range(4):
            step = np.eye(4)[k]*eps
            pp, rp = fk(q+step)
            pm, rm = fk(q-step)
            energy_fd[k] = M_LOAD*G_EXAMPLE*((pp+rp@com)[2]-(pm+rm@com)[2])/(2*eps)
        errors['COM_gravity_FD_Nm'] = max(errors['COM_gravity_FD_Nm'], np.max(abs(tau-energy_fd)))
    count = 0
    while count < samples:
        s = np.deg2rad(rng.uniform(LIMITS_DEG[:3, 0], LIMITS_DEG[:3, 1]))
        q = upright_q(s)
        if abs(q[3]) > np.pi/2: continue
        count += 1
        jr = reduced_jacobian(s)
        errors['upright_reduction_m_per_rad'] = max(errors['upright_reduction_m_per_rad'], np.max(abs(jr-jacobian(q)[:3]@N)))
        fd = np.column_stack([(fk(upright_q(s+np.eye(3)[k]*eps))[0]-
                               fk(upright_q(s-np.eye(3)[k]*eps))[0])/(2*eps) for k in range(3)])
        errors['upright_FD_m_per_rad'] = max(errors['upright_FD_m_per_rad'], np.max(abs(fd-jr)))
        u = LA*np.cos(s[1])+LB*np.cos(s[1]+s[2])+LT
        errors['determinant_m3_per_rad3'] = max(errors['determinant_m3_per_rad3'], abs(np.linalg.det(jr)+u*LA*LB*np.sin(s[2])))
    # Symbolic exact checks in the rotating radial/tangential basis.
    import sympy as sp
    qa, qb, l, m, t, d = sp.symbols('qa qb l m t d', real=True)
    a, b = l*sp.cos(qa)+m*sp.cos(qa+qb), l*sp.sin(qa)+m*sp.sin(qa+qb)
    jr_local = sp.Matrix([[d, -b, -m*sp.sin(qa+qb)], [a+t, 0, 0],
                          [0, a, m*sp.cos(qa+qb)]])
    assert sp.trigsimp(sp.expand_trig(jr_local.det()+(a+t)*l*m*sp.sin(qb)), method='fu') == 0
    # Planar 3R pose columns after invertible column subtraction.
    planar = sp.Matrix([[-l*sp.sin(qa), -m*sp.sin(qa+qb), 0],
                         [l*sp.cos(qa), m*sp.cos(qa+qb), 0], [0, 0, -1]])
    assert sp.trigsimp(planar.det()+l*m*sp.sin(qb)) == 0
    singular_cases = []
    # u=0 example lies within nominal position limits; collisions not assessed.
    q3 = np.deg2rad(-20.)
    radius = np.hypot(LA+LB*np.cos(q3), LB*np.sin(q3))
    delta = np.arctan2(LB*np.sin(q3), LA+LB*np.cos(q3))
    q2 = np.arccos(-LT/radius)-delta
    cases = [('extended', np.zeros(4), 3, 2),
             ('folded_outside_nominal_limits', upright_q([.2, .4, np.pi]), 3, 2),
             ('zero_u', upright_q([.2, q2, q3]), 4, 2)]
    for name, q, expected_full, expected_red in cases:
        rf = np.linalg.matrix_rank(jacobian(q), tol=1e-10)
        rr = np.linalg.matrix_rank(reduced_jacobian(q[:3]), tol=1e-10)
        assert (rf, rr) == (expected_full, expected_red)
        singular_cases.append({'name': name, 'q_deg': np.rad2deg(q).tolist(),
                               'rank_full': int(rf), 'rank_reduced': int(rr)})
    assert max(errors.values()) < 2e-8, errors
    assert errors['analytic_vs_geometric'] < 1e-12
    assert errors['determinant_m3_per_rad3'] < 1e-12
    for p in [A, B]:
        q = ik_adopted(p)
        assert np.max(abs(fk(q)[0]-p)) < 1e-12
        assert np.max(abs(fk(q)[1][:, 2]-[0, 0, 1])) < 1e-12
    return {'seed': seed, 'general_4R_cases': samples, 'upright_within_limits_cases': samples,
            'FD_step_rad': eps, 'FD_acceptance': 2e-8,
            'geometric_and_det_acceptance': 1e-12,
            'maximum_absolute_errors': errors, 'symbolic_identities': 2,
            'singular_cases': singular_cases, 'endpoint_checks': 2, 'failures': 0}


def make_plot(output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    q2 = np.deg2rad(55.)
    angles = np.linspace(-120., -.01, 500)
    data = []
    for q3d in angles:
        jr = reduced_jacobian([0., q2, np.deg2rad(q3d)])
        data.append(np.linalg.svd(jr, compute_uv=False))
    data = np.array(data)
    plt.rcParams.update({'font.size': 11, 'axes.spines.top': False, 'axes.spines.right': False})
    fig, ax = plt.subplots(figsize=(7.4, 3.7), layout='constrained')
    for i, label in enumerate(['Largest', 'Middle', 'Smallest']):
        ax.plot(angles, data[:, i], label=label, linewidth=2)
    ax.set(xlabel='Elbow angle q3 (degrees)', ylabel='Singular value (m/rad)',
           title='Upright position Jacobian at q1 = 0 and q2 = 55 degrees')
    ax.grid(alpha=.2); ax.legend(frameon=False, ncol=3)
    fig.savefig(output/'04_singular_values.png', dpi=200)
    plt.close(fig)


def verify_gravity(samples=1000, seed=20261126):
    """Check the CAD gravity model with independent energy and DH methods.

    General samples are mathematical consistency checks, not admissible paths.
    Four-decimal Word tables are compared with their rounding tolerance.
    """
    rng = np.random.default_rng(seed)
    eps, fd_tolerance, geometry_tolerance = 1e-6, 2e-8, 1e-12
    errors = {'total_potential_FD_Nm': 0., 'body_COM_Jacobian_Nm': 0.,
              'COM_position_closed_vs_DH_m': 0., 'potential_vs_COM_heights_J': 0.,
              'payload_vs_TCP_wrench_Nm': 0., 'offset_load_potential_FD_Nm': 0.}

    def check(q, mass=M_LOAD, com_cup=(0., 0., 0.)):
        contributions = gravity_torque_contributions(q, mass=mass, com_cup=com_cup)
        tau = contributions.sum(axis=0)
        energy_fd = np.array([
            (gravity_potential(q+np.eye(4)[k]*eps, mass=mass, com_cup=com_cup)
             - gravity_potential(q-np.eye(4)[k]*eps, mass=mass, com_cup=com_cup))/(2*eps)
            for k in range(4)])
        from_jacobians, positions = gravity_torques_from_com_jacobians(q, mass=mass, com_cup=com_cup)
        energy_geometry = G_EXAMPLE*np.dot([M_A, M_B, M_W, mass], positions[:, 2])
        errors['body_COM_Jacobian_Nm'] = max(
            errors['body_COM_Jacobian_Nm'], np.max(abs(contributions-from_jacobians)))
        errors['COM_position_closed_vs_DH_m'] = max(
            errors['COM_position_closed_vs_DH_m'],
            np.max(abs(body_com_positions(q, com_cup)-positions)))
        errors['potential_vs_COM_heights_J'] = max(
            errors['potential_vs_COM_heights_J'],
            abs(gravity_potential(q, mass=mass, com_cup=com_cup)-energy_geometry))
        errors['payload_vs_TCP_wrench_Nm'] = max(
            errors['payload_vs_TCP_wrench_Nm'],
            np.max(abs(contributions[-1]-holding_torques(q, mass=mass, com_cup=com_cup))))
        return float(np.max(abs(tau-energy_fd)))

    for _ in range(samples):
        q = rng.uniform(-np.pi, np.pi, 4)
        errors['total_potential_FD_Nm'] = max(errors['total_potential_FD_Nm'], check(q))
    # Also exercise nonzero axial/lateral offsets and varying rigid load masses.
    offset_samples = 100
    for _ in range(offset_samples):
        q = rng.uniform(-np.pi, np.pi, 4)
        com = rng.uniform([-.04, -.04, 0.], [.04, .04, .20])
        mass = rng.uniform(0., M_LOAD)
        errors['offset_load_potential_FD_Nm'] = max(
            errors['offset_load_potential_FD_Nm'], check(q, mass=mass, com_cup=com))

    # Each Word row is given to four decimals in N m. Do not imply 1e-12
    # agreement with unrounded reference values that the table does not supply.
    reference = {
        'A': np.array([[0., .2540, 0., 0.], [0., .7401, .2727, 0.],
                       [0., .6431, .3953, .1258], [0., 1.8668, 1.1606, .3924],
                       [0., 3.5041, 1.8287, .5182]]),
        'B': np.array([[0., .2230, 0., 0.], [0., .6662, .2559, 0.],
                       [0., .5962, .3787, .1258], [0., 1.7332, 1.1131, .3924],
                       [0., 3.2186, 1.7476, .5182]]),
    }
    endpoint_rounding_error, upright_height_error = 0., 0.
    for name, point in [('A', A), ('B', B)]:
        q = ik_adopted(point)
        contributions = gravity_torque_contributions(q)
        actual = np.vstack([contributions, contributions.sum(axis=0)])
        endpoint_rounding_error = max(endpoint_rounding_error, np.max(abs(actual-reference[name])))
        upright_height_error = max(upright_height_error, np.max(abs(
            complete_holding_torques(q)-complete_holding_torques(q, com_cup=(0., 0., .20)))))
        # A zero extra payload removes cup/contents only; it is not an empty cup.
        assert np.max(abs(complete_holding_torques(q, mass=0.)
                          -contributions[:3].sum(axis=0))) < geometry_tolerance
    assert errors['total_potential_FD_Nm'] < fd_tolerance, errors
    assert errors['offset_load_potential_FD_Nm'] < fd_tolerance, errors
    for key in ['body_COM_Jacobian_Nm', 'COM_position_closed_vs_DH_m',
                'potential_vs_COM_heights_J', 'payload_vs_TCP_wrench_Nm']:
        assert errors[key] < geometry_tolerance, (key, errors)
    assert endpoint_rounding_error <= 5e-5+1e-12
    assert upright_height_error < geometry_tolerance
    assert abs(M_A+M_B+M_W-.86598) < geometry_tolerance
    assert abs(M_A+M_B+M_W+M_LOAD-1.36598) < geometry_tolerance
    return {
        'seed': seed, 'general_4R_cases': samples,
        'joint_sampling_rad': [-float(np.pi), float(np.pi)],
        'general_sample_load_COM_cup_m': [0., 0., 0.],
        'additional_rigid_offset_load_cases': offset_samples,
        'FD_step_rad': eps, 'FD_acceptance_Nm': fd_tolerance,
        'geometric_acceptance_in_each_checks_units': geometry_tolerance,
        'maximum_absolute_errors': errors,
        'endpoint_Word_rounding_error_Nm': float(endpoint_rounding_error),
        'endpoint_Word_rounding_acceptance_Nm': 5e-5,
        'upright_COM_height_difference_Nm': float(upright_height_error),
        'upright_COM_heights_tested_m': [0., .20],
        'endpoint_checks': 2, 'no_extra_payload_checks': 2, 'failures': 0,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, default=Path('chapter04_results'))
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    report = {'model_specification': MODEL_SPECIFICATION,
              'model': {'h': H, 'L_A': LA, 'L_B': LB, 'L_T': LT, 'd3': D3},
              'payload_kg': M_LOAD, 'gravity_example_m_s2': G_EXAMPLE,
              'gravity_vector_base_m_s2': [0., 0., -G_EXAMPLE],
              'load_COM_cup_m_for_endpoint_results': [0., 0., 0.],
              'CAD_mass_properties': cad_property_records(),
              'scope': 'Gravitational holding torques of three CAD pieces and rigid load only',
              'legacy_key_note': 'reduced_generalized_holding_Nm is payload only; use total_reduced_generalized_holding_Nm for all bodies',
              'A': diagnostics(A), 'B': diagnostics(B), 'verification': verify(),
              'gravity_verification': verify_gravity()}
    (args.output_dir/'04_results.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    make_plot(args.output_dir)
    print(json.dumps(report, indent=2))


if __name__ == '__main__': main()
