import numpy as np
from typing import Optional
from .utils import LANE_WIDTH

# Quintic polynomial for lateral motion d(t)

def quintic_coeffs(d0, v0, a0, dT, vT, aT, T):
    A = np.array([[0,0,0,0,0,1],
                  [T**5,T**4,T**3,T**2,T,1],
                  [0,0,0,0,1,0],
                  [5*T**4,4*T**3,3*T**2,2*T,1,0],
                  [0,0,0,2,0,0],
                  [20*T**3,12*T**2,6*T,2,0,0]], float)
    b = np.array([d0, dT, v0, vT, a0, aT], float)
    return np.linalg.solve(A, b)


def sample_candidates(ego, behavior: str, route_lane_fn: Optional[callable], n_lanes=3):
    cl = int(round(ego.lane_index))
    rl = route_lane_fn(ego.s) if route_lane_fn else cl
    lanes = {cl, rl}
    if behavior == 'LC_LEFT' and cl > 0:
        lanes.add(cl-1)
    if behavior == 'LC_RIGHT' and cl < n_lanes-1:
        lanes.add(cl+1)
    horizons = [3.0, 4.0, 5.0]
    return [(ln, T) for ln in sorted(lanes) for T in horizons]


def evaluate(d_traj, t, ego, other_vehicles):
    dt = t[1]-t[0] if len(t) > 1 else 0.1
    j = np.gradient(np.gradient(np.gradient(d_traj, dt), dt), dt)
    jerk_cost = float(np.sum(j**2) * dt)
    # Simple collision margin in d-s space
    s_traj = ego.x + max(ego.vx, 0.1) * t
    min_dist = 1e9
    for v in other_vehicles:
        if getattr(v, 'is_ego', False):
            continue
        s_other = v.x + v.vx * t
        d_other = (v.lane_index - 1) * LANE_WIDTH
        dist = np.sqrt((s_traj - s_other)**2 + (d_traj - d_other)**2)
        md = float(np.min(dist))
        if md < min_dist:
            min_dist = md
    col_cost = 0.0
    if min_dist < 5.0:
        col_cost += 1e6
    elif min_dist < 15.0:
        col_cost += (15.0 - min_dist) * 100.0
    return jerk_cost + col_cost


def plan_lattice(ego, behavior: str, vehicles, route_lane_fn: Optional[callable], dt=0.2):
    d0 = (ego.lane_index - 1) * LANE_WIDTH
    v0 = 0.0
    a0 = 0.0
    vx0 = max(ego.vx, 0.1)
    best = None
    best_cost = 1e12
    best_lane = int(round(ego.lane_index))
    best_idx = 0
    cands = []
    for idx, (lane_T, T) in enumerate(sample_candidates(ego, behavior, route_lane_fn)):
        t = np.arange(0, T + 1e-6, dt)
        dT = (lane_T - 1) * LANE_WIDTH
        coeffs = quintic_coeffs(d0, v0, a0, dT, 0.0, 0.0, T)
        d_traj = np.polyval(coeffs[::-1], t)
        x_traj = ego.x + vx0 * t
        cands.append({'lane': lane_T, 'T': T, 'd': d_traj, 't': t, 'x': x_traj})
        cost = evaluate(d_traj, t, ego, vehicles)
        rl = route_lane_fn(ego.s) if route_lane_fn else int(round(ego.lane_index))
        cost += abs(lane_T - rl) * 50.0 + (T - 4.0)**2 * 5.0
        if cost < best_cost:
            best_cost = cost
            best_lane = lane_T
            best = (x_traj, d_traj, t)
            best_idx = idx
    x, y, t = best
    return {'x': x, 'y': y, 't': t, 'target_lane': best_lane, 'candidates': cands, 'best_index': best_idx}
