#!/usr/bin/env python3
"""
Profile Generator Demo (Python)

- Single solver: CasADi-based minimum-time optimizer with coupled Elevator+Arm dynamics.
- Input: sequence of mechanism state snapshots (no explicit time), per-mechanism constraints.
- Output: time-parameterized setpoints (pos/vel/acc) sampled at dt.
- Extras: dynamic visualization (pos/vel/acc curves + simple 2D schematic), JSON export compatible
  with SetpointGroupJsonLoader.
"""

from dataclasses import dataclass
from typing import Dict, List, Tuple
import math
import json
import os

import matplotlib.pyplot as plt
import matplotlib.animation as animation

try:
    import casadi as ca  # Optional – only needed for CasADi solver
    HAS_CASADI = True
except Exception:
    HAS_CASADI = False

# ------------------------- Data Models -------------------------

@dataclass
class Constraints:
    max_vel: float
    max_acc: float
    jerk_max: float | None = None  # Optional jerk bound
    pos_min: float | None = None   # Optional position bounds
    pos_max: float | None = None
    # Optional actuator limit (force for linear mechanisms, torque for rotational)
    # When set, the coupled-dynamics solver will enforce |effort| <= effort_max.
    effort_max: float | None = None
    # Per-mechanism cost weights (all optional, default 0)
    v_cost: float = 0.0
    a_cost: float = 0.0
    j_cost: float = 0.0
    x_cost: float = 0.0
    # Effort cost (applies to actuator usage)
    u_cost: float = 0.0

@dataclass
class MechanismState:
    position: float
    velocity: float | None = None

@dataclass
class Sample:
    t: float
    position: float
    velocity: float
    acceleration: float

# Physical system parameters for coupled dynamics mode
@dataclass
class SystemParams:
    elevator_mass: float         # kg (carriage + payload + arm structure mass that translates)
    arm_mass: float              # kg (rotating link effective mass)
    arm_cg_length: float         # m (distance pivot->COM)
    arm_moi: float               # kg*m^2 (about pivot)
    gravity: float = 9.81

# (Removed) Trapezoid and simple snapshot solvers – only coupled-dynamics kept per user request

    # ------------------------- CasADi (Coupled Dynamics, Force/Torque Limited) -------------------------

def casadi_optimize_coupled_dynamics(
    snapshots: List[Dict[str, MechanismState]],
    constraints: Dict[str, Constraints],
    params: SystemParams,
    dt_hint: float = 0.02,
    N: int = 200,
) -> List[Dict]:
    """Minimum-time trajectory with coupled Elevator+Arm dynamics and actuator limits.

    States per grid node k: z, vz, theta, omega
    Controls per interval k: F (elevator force), tau (arm torque)

    Dynamics (quasi-rigid, translating base):
      Solve linear system for [a_z, alpha] each step:
        [ m_tot                 m_arm*l*cosθ ] [a_z   ] = [ F - m_tot*g + m_arm*l*ω^2*sinθ ]
        [ m_arm*l*cosθ          I            ] [alpha ]   [ τ - m_arm*g*l*cosθ           ]

      Then integrate with forward Euler:
        z_{k+1}     = z_k     + vz_k    * dt
        vz_{k+1}    = vz_k    + a_z_k   * dt
        theta_{k+1} = theta_k + omega_k * dt
        omega_{k+1} = omega_k + alpha_k * dt

    Waypoints: hard pass-through with free local timing via grid interpolation; start/end also pin velocities.
    Bounds: actuator limits |F|<=Fmax, |tau|<=Tmax and optional pos/vel limits from Constraints.
    Objective: minimize T + per-mechanism penalties on v/a/x as configured in Constraints.
    """
    if not HAS_CASADI:
        raise RuntimeError("CasADi is not installed. Install casadi to use coupled-dynamics solver.")

    # Expect 'Elevator' and 'Arm' keys in snapshots
    if len(snapshots) < 2:
        raise ValueError("Need at least 2 state snapshots")
    if 'Elevator' not in snapshots[0] or 'Arm' not in snapshots[0]:
        raise ValueError("Snapshots must include 'Elevator' and 'Arm'")

    c_e = constraints.get('Elevator')
    c_a = constraints.get('Arm')
    if c_e is None or c_a is None:
        raise ValueError("Missing constraints for 'Elevator' or 'Arm'")

    m_tot = params.elevator_mass + params.arm_mass
    m_arm = params.arm_mass
    l_cg = params.arm_cg_length
    I = params.arm_moi
    g = params.gravity

    opti = ca.Opti()
    T = opti.variable()
    opti.set_initial(T, 5.0)
    opti.subject_to(T > 0.1)
    opti.subject_to(T <= 60.0)
    dt = T / N

    # States and controls
    z = opti.variable(N + 1)
    vz = opti.variable(N + 1)
    th = opti.variable(N + 1)
    om = opti.variable(N + 1)
    F = opti.variable(N)
    tau = opti.variable(N)

    # ------------------------- Initialization (trapezoid guess) -------------------------
    # Heuristic initial T based on distances and velocity caps (ensure feasibility vs max_vel)
    e0 = snapshots[0]['Elevator'].position
    ef = snapshots[-1]['Elevator'].position
    a0 = snapshots[0]['Arm'].position
    af = snapshots[-1]['Arm'].position
    dz = abs(ef - e0)
    dth = abs(af - a0)
    ve = max(1e-3, float(c_e.max_vel))
    va = max(1e-3, float(c_a.max_vel))
    # Ensure T large enough so that average speed <= 0.9*max_vel
    T_min_e = dz / (0.9 * ve) if dz > 0 else 0.0
    T_min_a = dth / (0.9 * va) if dth > 0 else 0.0
    T_guess = max(1.5 * max(T_min_e, T_min_a, 0.5), 1.0)
    opti.set_initial(T, T_guess)

    def build_trap_profile(x_start: float, x_end: float, v_max: float, T_tot: float, steps: int):
        D = x_end - x_start
        sgn = 1.0 if D >= 0 else -1.0
        D_abs = abs(D)
        v_max_abs = max(1e-6, abs(v_max))
        # Choose fractions for accel/flat/decel
        ratio = D_abs / (v_max_abs * max(1e-6, T_tot))
        ratio = min(max(ratio, 0.0), 1.0)
        f_acc = 0.5 * (1.0 - ratio)
        f_acc = min(max(f_acc, 0.05), 0.45)
        f_flat = 1.0 - 2.0 * f_acc
        v_plateau = (D_abs / max(1e-6, T_tot * (f_flat + f_acc)))
        v_plateau = min(v_plateau, v_max_abs)
        t_acc = f_acc * T_tot
        t_flat = f_flat * T_tot
        t_dec = t_acc
        dtg = T_tot / steps
        x_list = []
        v_list = []
        x = x_start
        v = 0.0
        for k in range(steps + 1):
            t = k * dtg
            if t <= t_acc:
                v = v_plateau * (t / max(1e-6, t_acc))
            elif t <= t_acc + t_flat:
                v = v_plateau
            else:
                t2 = t - (t_acc + t_flat)
                v = v_plateau * max(0.0, 1.0 - t2 / max(1e-6, t_dec))
            v_s = sgn * v
            if k == 0:
                x = x_start
            else:
                x = x + v_s * dtg
            x_list.append(x)
            v_list.append(v_s)
        # Adjust final exactly
        x_list[-1] = x_end
        v_list[-1] = 0.0
        return x_list, v_list

    dt_guess = T_guess / N
    z_init, vz_init = build_trap_profile(e0, ef, ve, T_guess, N)
    th_init, om_init = build_trap_profile(a0, af, va, T_guess, N)
    opti.set_initial(z, z_init)
    opti.set_initial(th, th_init)
    opti.set_initial(vz, vz_init)
    opti.set_initial(om, om_init)

    # Compute approximate accelerations and initialize controls via inverse dynamics
    Fmax = c_e.effort_max if c_e.effort_max is not None else 1e6
    Tmax = c_a.effort_max if c_a.effort_max is not None else 1e6
    F_init = []
    tau_init = []
    for k in range(N):
        a_z_k = (vz_init[k+1] - vz_init[k]) / max(1e-6, dt_guess)
        alpha_k = (om_init[k+1] - om_init[k]) / max(1e-6, dt_guess)
        th_k = th_init[k]
        om_k = om_init[k]
        s = math.sin(th_k)
        c = math.cos(th_k)
        A11 = m_tot
        A12 = m_arm * l_cg * c
        A21 = A12
        A22 = I
        b1 = A11 * a_z_k + A12 * alpha_k
        b2 = A21 * a_z_k + A22 * alpha_k
        F_k = b1 + m_tot * g - m_arm * l_cg * (om_k ** 2) * s
        tau_k = b2 + m_arm * g * l_cg * c
        F_k = max(-Fmax, min(Fmax, F_k))
        tau_k = max(-Tmax, min(Tmax, tau_k))
        F_init.append(F_k)
        tau_init.append(tau_k)
    opti.set_initial(F, F_init)
    opti.set_initial(tau, tau_init)

    # Actuator limits (only from per-mechanism Constraints)
    Fmax = c_e.effort_max if c_e.effort_max is not None else 1e12
    Tmax = c_a.effort_max if c_a.effort_max is not None else 1e12
    opti.subject_to(F <= Fmax)
    opti.subject_to(F >= -Fmax)
    opti.subject_to(tau <= Tmax)
    opti.subject_to(tau >= -Tmax)

    # Optional kinematic bounds
    if c_e.pos_min is not None:
        opti.subject_to(z >= c_e.pos_min)
    if c_e.pos_max is not None:
        opti.subject_to(z <= c_e.pos_max)
    if c_a.pos_min is not None:
        opti.subject_to(th >= c_a.pos_min)
    if c_a.pos_max is not None:
        opti.subject_to(th <= c_a.pos_max)
    # Velocity caps if provided (treat as soft optional; enforce if given)
    if c_e.max_vel is not None:
        opti.subject_to(vz <= c_e.max_vel)
        opti.subject_to(vz >= -c_e.max_vel)
    if c_a.max_vel is not None:
        opti.subject_to(om <= c_a.max_vel)
        opti.subject_to(om >= -c_a.max_vel)

    # Discrete dynamics with per-step acceleration recovered from linear system
    reg = 0
    for k in range(N):
        s = ca.sin(th[k])
        c = ca.cos(th[k])

        A11 = m_tot
        A12 = m_arm * l_cg * c
        A21 = A12
        A22 = I

        b1 = F[k] - m_tot * g + m_arm * l_cg * (om[k] ** 2) * s
        b2 = tau[k] - m_arm * g * l_cg * c

        A = ca.vertcat(
            ca.hcat([A11, A12]),
            ca.hcat([A21, A22])
        )
        b = ca.vertcat(b1, b2)
        a_z_k, alpha_k = ca.vertsplit(ca.solve(A, b))

        # Integrate
        opti.subject_to(z[k+1]  == z[k]  + vz[k] * dt)
        opti.subject_to(vz[k+1] == vz[k] + a_z_k * dt)
        opti.subject_to(th[k+1] == th[k] + om[k] * dt)
        opti.subject_to(om[k+1] == om[k] + alpha_k * dt)

        # Per-mechanism penalties (use provided weights)
        if c_e.v_cost:
            reg += c_e.v_cost * ca.sumsqr(vz[k])
        if c_e.a_cost:
            reg += c_e.a_cost * ca.sumsqr(a_z_k)
        if c_e.x_cost:
            reg += c_e.x_cost * ca.sumsqr(z[k])
        if c_e.u_cost:
            reg += c_e.u_cost * ca.sumsqr(F[k])

        if c_a.v_cost:
            reg += c_a.v_cost * ca.sumsqr(om[k])
        if c_a.a_cost:
            reg += c_a.a_cost * ca.sumsqr(alpha_k)
        if c_a.x_cost:
            reg += c_a.x_cost * ca.sumsqr(th[k])
        if c_a.u_cost:
            reg += c_a.u_cost * ca.sumsqr(tau[k])

    # Waypoints: hard-pin start/end; intermediate as soft targets (free timing)
    M = len(snapshots)
    if M >= 1:
        snap0 = snapshots[0]
        e0_wp = snap0['Elevator']
        a0_wp = snap0['Arm']
        opti.subject_to(z[0] == e0_wp.position)
        opti.subject_to(th[0] == a0_wp.position)
        v_e0 = e0_wp.velocity if e0_wp.velocity is not None else 0.0
        v_a0 = a0_wp.velocity if a0_wp.velocity is not None else 0.0
        opti.subject_to(vz[0] == v_e0)
        opti.subject_to(om[0] == v_a0)
    if M >= 2:
        snapf = snapshots[-1]
        ef_wp = snapf['Elevator']
        af_wp = snapf['Arm']
        opti.subject_to(z[N] == ef_wp.position)
        opti.subject_to(th[N] == af_wp.position)
        v_ef = ef_wp.velocity if ef_wp.velocity is not None else 0.0
        v_af = af_wp.velocity if af_wp.velocity is not None else 0.0
        opti.subject_to(vz[N] == v_ef)
        opti.subject_to(om[N] == v_af)

    # Allocate indices for intermediate waypoints by kinematic distance estimate (not equal by time),
    # then enforce hard pass-through using linear interpolation within that interval with a free
    # local time parameter alpha_j in [0,1].
    if M > 2:
        # Choose the best base segment using the initial guess trajectory to minimize distance
        def project_alpha(p0z: float, p0t: float, p1z: float, p1t: float, wz: float, wt: float) -> Tuple[int, float, float]:
            dz = p1z - p0z
            dt_ = p1t - p0t
            denom = dz * dz + dt_ * dt_
            if denom <= 1e-12:
                return 0, 0.0, (wz - p0z) * (wz - p0z) + (wt - p0t) * (wt - p0t)
            num = (wz - p0z) * dz + (wt - p0t) * dt_
            alpha = max(0.0, min(1.0, num / denom))
            ez = p0z + alpha * dz
            et = p0t + alpha * dt_
            err = (wz - ez) * (wz - ez) + (wt - et) * (wt - et)
            return 0, alpha, err

        for j in range(1, M - 1):
            e_wp = snapshots[j]['Elevator']
            a_wp = snapshots[j]['Arm']
            best_idx = 0
            best_alpha = 0.5
            best_err = float('inf')
            # scan all segments [k,k+1] on initial guess
            for k in range(N):
                _, alpha_guess, err = project_alpha(z_init[k], th_init[k], z_init[k + 1], th_init[k + 1], e_wp.position, a_wp.position)
                if err < best_err:
                    best_err = err
                    best_idx = k
                    best_alpha = alpha_guess
            idx = max(0, min(N - 1, best_idx))
            alpha_j = opti.variable()
            opti.set_initial(alpha_j, best_alpha)
            opti.subject_to(alpha_j >= 0)
            opti.subject_to(alpha_j <= 1)
            # Hard pass-through via linear interpolation within [idx, idx+1]
            opti.subject_to((1 - alpha_j) * z[idx] + alpha_j * z[idx + 1] == e_wp.position)
            opti.subject_to((1 - alpha_j) * th[idx] + alpha_j * th[idx + 1] == a_wp.position)

    # Objective: minimize time + any user-provided per-mechanism regularization
    opti.minimize(T + reg)

    # IPOPT settings (more robust near tight limits)
    opti.solver('ipopt', {
        'print_time': 0,
    }, {
        'tol': 1e-4,
        'acceptable_tol': 1e-3,
        'max_iter': 2000,
        'mu_strategy': 'adaptive',
        'hessian_approximation': 'limited-memory',
        'print_level': 0,
        'linear_solver': 'mumps',
    })

    sol = opti.solve()
    T_opt = float(sol.value(T))
    dt_opt = T_opt / N

    # Extract solution arrays
    z_val = sol.value(z)
    vz_val = sol.value(vz)
    th_val = sol.value(th)
    om_val = sol.value(om)
    F_val = sol.value(F)
    tau_val = sol.value(tau)

    # Recompute accelerations per step for export
    a_z_list: List[float] = []
    al_list: List[float] = []
    for k in range(N):
        s = math.sin(th_val[k])
        c = math.cos(th_val[k])
        A11 = m_tot
        A12 = m_arm * l_cg * c
        A21 = A12
        A22 = I
        b1 = F_val[k] - m_tot * g + m_arm * l_cg * (om_val[k] ** 2) * s
        b2 = tau_val[k] - m_arm * g * l_cg * c
        det = A11 * A22 - A12 * A21
        a_z_k = ( A22 * b1 - A12 * b2) / det
        al_k  = (-A21 * b1 + A11 * b2) / det
        a_z_list.append(float(a_z_k))
        al_list.append(float(al_k))

    # For the last node, repeat last accel
    a_z_list.append(a_z_list[-1])
    al_list.append(al_list[-1])
    # Build force/torque lists to length N+1 for visualization convenience
    F_list = list(map(float, F_val))
    tau_list = list(map(float, tau_val))
    if len(F_list) > 0:
        F_list.append(F_list[-1])
    else:
        F_list.append(0.0)
    if len(tau_list) > 0:
        tau_list.append(tau_list[-1])
    else:
        tau_list.append(0.0)

    # Build timeline
    timeline: List[Dict] = []
    wheel_distance = 0.30  # m, distance from elevator center to wheel contact point
    wheel_separation = 0.60  # m, distance between left and right wheels
    for i in range(N + 1):
        z_pos = float(z_val[i])
        th_pos = float(th_val[i])

        # Get current accelerations/velocities
        a_z_current = float(a_z_list[i])
        alpha_current = float(al_list[i])
        om_current = float(om_val[i])

        # Resolve control efforts at this sample (axis forces/torques)
        F_axis = float(F_list[i]) if i < len(F_list) else float(F_list[-1])
        tau_axis = float(tau_list[i]) if i < len(tau_list) else float(tau_list[-1])

        # Component-wise feedforward decomposition (consistent with model)
        m_tot = params.elevator_mass + params.arm_mass
        g = params.gravity
        l_cg = params.arm_cg_length
        I = params.arm_moi
        c = math.cos(th_pos)
        s = math.sin(th_pos)

        # Elevator FF components (units: N)
        elev_ff_gravity = m_tot * g
        elev_ff_inertia = m_tot * a_z_current
        elev_ff_coupling = params.arm_mass * l_cg * c * alpha_current
        elev_ff_gyro = -params.arm_mass * l_cg * (om_current ** 2) * s
        elev_ff_total = F_axis  # already includes all components

        # Arm FF components (units: N*m)
        arm_ff_gravity = params.arm_mass * g * l_cg * c
        arm_ff_inertia = I * alpha_current
        arm_ff_coupling = params.arm_mass * l_cg * c * a_z_current
        arm_ff_total = tau_axis  # already includes all components

        # Calculate moment about center (elevator base) for wheels visualization
        elevator_moment_center = params.elevator_mass * g * wheel_distance
        arm_moment_center = params.arm_mass * g * (wheel_distance + l_cg * c)
        elevator_inertial_moment = params.elevator_mass * a_z_current * wheel_distance
        arm_inertial_moment = params.arm_mass * l_cg * (
            alpha_current * c - om_current**2 * s
        ) * wheel_distance

        total_moment_center = (
            elevator_moment_center + arm_moment_center +
            elevator_inertial_moment + arm_inertial_moment
        )

        # Calculate moments about left and right wheels
        total_force = (params.elevator_mass + params.arm_mass) * g
        left_wheel_moment = total_moment_center - (total_force * wheel_separation / 2)
        right_wheel_moment = total_moment_center + (total_force * wheel_separation / 2)

        entry = {
            'time': i * dt_opt,
            'setpoints': {
                'Elevator': {
                    'position': z_pos,
                    'velocity': float(vz_val[i]),
                    'acceleration': float(a_z_current),
                    'ff': {
                        'axis': float(elev_ff_total),
                        'components': {
                            'gravity': float(elev_ff_gravity),
                            'inertia': float(elev_ff_inertia),
                            'gyro': float(elev_ff_gyro),
                            # Non-summed component (loader ignores, useful for debug)
                            'coupling': float(elev_ff_coupling),
                        }
                    }
                },
                'Arm': {
                    'position': th_pos,
                    'velocity': float(om_current),
                    'acceleration': float(alpha_current),
                    'torque': float(tau_axis),
                    'ff': {
                        'axis': float(arm_ff_total),
                        'components': {
                            'gravity': float(arm_ff_gravity),
                            'inertia': float(arm_ff_inertia),
                            # Non-summed component (loader ignores, useful for debug)
                            'coupling': float(arm_ff_coupling),
                        }
                    }
                },
            },
            'left_wheel_moment': left_wheel_moment,
            'right_wheel_moment': right_wheel_moment
        }
        timeline.append(entry)

    return timeline
# (Removed) compose_profiles – not needed when only coupled-dynamics solver is used

# ------------------------- Export JSON -------------------------

def export_setpoint_json(timeline: List[Dict], filename: str) -> str:
    """Export in SetpointGroupJsonLoader-compatible format to deploy dir.
    Returns absolute path written.
    """
    export = { 'timeline': [] }
    for entry in timeline:
        t = entry['time']
        sp = {}
        for name, v in entry['setpoints'].items():
            item = {
                'pos': float(v['position']),
                'vel': float(v['velocity']),
                'acc': float(v['acceleration']),
            }
            # Include feedforward if provided
            if 'ff' in v:
                item['ff'] = v['ff']
            sp[name] = item
        export['timeline'].append({ 't': float(t), 'setpoints': sp })

    # Write to ../src/main/deploy/<filename>
    deploy_rel = os.path.join('..', 'src', 'main', 'deploy', filename)
    os.makedirs(os.path.dirname(deploy_rel), exist_ok=True)
    with open(deploy_rel, 'w', encoding='utf-8') as f:
        json.dump(export, f, indent=2, ensure_ascii=False)
    return os.path.abspath(deploy_rel)

# ------------------------- Visualization -------------------------

def visualize(timeline: List[Dict], mechanisms: List[str], elevator_name: str = 'Elevator',
              arm_name: str = 'Arm', arm_length: float = 0.5, playback_speed: float = 1.0,
              loop: bool = True):
    """Visualize pos/vel/acc and a simple 2D schematic of Elevator+Arm."""
    import numpy as np
    import time
    import itertools

    times = np.array([e['time'] for e in timeline])
    # Use wall-clock to synchronize playback with physical time
    t0 = time.perf_counter()
    duration = float(times[-1]) if len(times) > 0 else 0.0
    ani_holder = {'ani': None}
    done_flag = {'done': False}

    fig = plt.figure(figsize=(12, 10))
    ax_pos = fig.add_subplot(3, 2, 1)
    ax_vel = fig.add_subplot(3, 2, 2)
    ax_acc = fig.add_subplot(3, 2, 3)
    ax_torque = fig.add_subplot(3, 2, 4)
    ax_2d = fig.add_subplot(3, 2, (5, 6))

    colors = ['tab:blue', 'tab:orange', 'tab:green', 'tab:red', 'tab:purple']

    # Static curves
    for idx, name in enumerate(mechanisms):
        col = colors[idx % len(colors)]
        pos = np.array([e['setpoints'].get(name, {}).get('position', 0.0) for e in timeline])
        vel = np.array([e['setpoints'].get(name, {}).get('velocity', 0.0) for e in timeline])
        acc = np.array([e['setpoints'].get(name, {}).get('acceleration', 0.0) for e in timeline])
        ax_pos.plot(times, pos, label=name, color=col)
        ax_vel.plot(times, vel, label=name, color=col)
        ax_acc.plot(times, acc, label=name, color=col)
        if name == arm_name:
            tq = np.array([e['setpoints'].get(name, {}).get('torque', 0.0) for e in timeline])
            ax_torque.plot(times, tq, label=f"{name} torque", color=col)

    ax_pos.set_title('Position')
    ax_vel.set_title('Velocity')
    ax_acc.set_title('Acceleration')
    ax_torque.set_title('Torque (Arm)')
    for ax in (ax_pos, ax_vel, ax_acc, ax_torque):
        ax.set_xlabel('t (s)')
        ax.grid(True)
        ax.legend()
    
    # Plot wheel moments
    left_wheel_moments = np.array([e.get('left_wheel_moment', 0.0) for e in timeline])
    right_wheel_moments = np.array([e.get('right_wheel_moment', 0.0) for e in timeline])
    ax_torque.plot(times, left_wheel_moments, label='Left Wheel Moment', color='tab:green', linestyle='--')
    ax_torque.plot(times, right_wheel_moments, label='Right Wheel Moment', color='tab:red', linestyle='--')
    ax_torque.set_title('Torque (Arm) & Wheel Moments')

    # 2D schematic animation (Elevator + Arm)
    ax_2d.set_title('Schematic (Elevator + Arm)')
    ax_2d.set_xlim(-arm_length * 1.2, arm_length * 1.2)
    ax_2d.set_ylim(0, 1.5)
    ax_2d.set_aspect('equal')
    ax_2d.grid(True)

    elevator_line, = ax_2d.plot([0, 0], [0, 0], lw=4, color='gray')
    arm_line, = ax_2d.plot([0, 0], [0, 0], lw=4, color='tab:red')

    time_text = ax_2d.text(0.02, 0.95, '', transform=ax_2d.transAxes)

    def frame(_):
        # Map wall-clock elapsed to trajectory time
        t_elapsed = (time.perf_counter() - t0) * max(1e-6, playback_speed)
        if loop and duration > 0.0:
            t_now = t_elapsed % duration
        else:
            t_now = min(t_elapsed, duration)
        # Find nearest index at or before current time
        if len(times) > 0:
            idx = int(np.searchsorted(times, t_now, side='right') - 1)
            idx = max(0, min(idx, len(timeline) - 1))
        else:
            idx = 0

        sp = timeline[idx]['setpoints']
        elev_h = sp.get(elevator_name, {}).get('position', 0.0)
        arm_ang = sp.get(arm_name, {}).get('position', 0.0)  # radians for Arm

        # Elevator line from (0,0) to (0, elev_h)
        elevator_line.set_data([0.0, 0.0], [0.0, elev_h])
        # Arm pivot at (0, elev_h)
        x_end = arm_length * math.cos(arm_ang)
        y_end = elev_h + arm_length * math.sin(arm_ang)
        arm_line.set_data([0.0, x_end], [elev_h, y_end])
        # show time label only
        time_text.set_text(f"t = {t_now:.3f} s")

        # Stop when finished (only if not looping)
        if (not loop) and (not done_flag['done']) and t_elapsed >= duration:
            done_flag['done'] = True
            if ani_holder['ani'] is not None:
                ani_holder['ani'].event_source.stop()
        return elevator_line, arm_line, time_text

    # Drive frames at ~60 FPS; frame() computes the correct index from wall-clock
    ani = animation.FuncAnimation(fig, frame, frames=itertools.count(), interval=16, blit=True, repeat=loop)
    ani_holder['ani'] = ani
    plt.tight_layout()
    plt.show()

# ------------------------- Demo Main -------------------------

def demo():
    """Demo using Elevator + Arm snapshots – requires CasADi coupled-dynamics solver."""
    dt = 0.02

    # Constraints (SI units; Arm in radians)
    constraints = {
        'Elevator': Constraints(
            max_vel=100.0, max_acc=120.0, jerk_max=1000.0, pos_min=0.0, pos_max=1.4,
            v_cost=0, a_cost=0, x_cost=0.0, u_cost=0,
            effort_max=650  # set to override SystemParams.elevator_force_max if desired
        ),
        'Arm': Constraints(
            max_vel=7.5, max_acc=5000.0, jerk_max=1000.0, pos_min=-3.8, pos_max=3.8,
            v_cost=0, a_cost=0, x_cost=0.0, u_cost=0,
            effort_max=60  # set to override SystemParams.arm_torque_max if desired
        ),
    }

    # Snapshots (no time)
    snapshots: List[Dict[str, MechanismState]] = [
        {
            'Elevator': MechanismState(position=0.62, velocity=0.0),
            'Arm':      MechanismState(position=math.radians(-70-90+360), velocity=0.0),
        },
        # {
        #     'Elevator': MechanismState(position=1.25, velocity=None),
        #     'Arm':      MechanismState(position=math.radians(), velocity=None),
        # },
        {
            'Elevator': MechanismState(position=1.38, velocity=0.0),
            'Arm':      MechanismState(position=math.radians(137-90), velocity=0.0),
        }
    ]

    if not HAS_CASADI:
        raise RuntimeError("CasADi is required for the coupled-dynamics solver. Please install casadi.")

    # Placeholder physical params for coupled dynamics (tune to your robot)
    params = SystemParams(
        elevator_mass=16.0,       # kg (carriage + payload + portion of arm translating)
        arm_mass=4.2,             # kg (effective rotating mass)
        arm_cg_length=0.35,       # m (pivot -> arm COM)
        arm_moi=0.5,              # kg*m^2 (about pivot)
        gravity=9.81,
    )
    print("Using CasADi coupled-dynamics solver (with gravity and actuator limits)...")
    timeline = casadi_optimize_coupled_dynamics(
        snapshots, constraints, params, dt_hint=dt, N=200
    )

    # Export JSON compatible with SetpointGroupJsonLoader
    out_path = export_setpoint_json(timeline, 'generated_profile.json')
    print(f"Exported to: {out_path}")

    # Visualize
    visualize(timeline, mechanisms=['Elevator', 'Arm'])


if __name__ == '__main__':
    demo()
