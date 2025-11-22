import numpy as np

MASS = 1500.0
IZ = 2500.0
LF = 1.2
LR = 1.6
CF = 80000.0
CR = 80000.0
MAX_STEER = np.deg2rad(25.0)


def stanley_steer(ego, target_lane_center_y, k=1.5):
    e_y = target_lane_center_y - ego.y
    e_psi = -ego.yaw
    v = max(ego.vx, 0.1)
    delta = e_psi + np.arctan2(k * e_y, v)
    return float(np.clip(delta, -MAX_STEER, MAX_STEER))


def update_dynamics(ego, a_long, delta, dt):
    vx = max(ego.vx, 0.1)
    vy = ego.vy
    r = ego.r
    psi = ego.yaw

    alpha_f = delta - (vy + LF * r) / vx
    alpha_r = -(vy - LR * r) / vx

    Fyf = CF * alpha_f
    Fyr = CR * alpha_r

    ax = a_long - (Fyf * np.sin(delta)) / MASS + vy * r
    ay = (Fyf * np.cos(delta) + Fyr) / MASS - vx * r

    r_dot = (LF * Fyf * np.cos(delta) - LR * Fyr) / IZ

    vx = np.clip(vx + ax * dt, 0.0, 40.0)
    vy = vy + ay * dt
    r = r + r_dot * dt
    psi = psi + r * dt

    x_dot = vx * np.cos(psi) - vy * np.sin(psi)
    y_dot = vx * np.sin(psi) + vy * np.cos(psi)

    ego.x += x_dot * dt
    ego.y += y_dot * dt
    ego.vx = vx
    ego.vy = vy
    ego.r = r
    ego.yaw = psi
    ego.s = ego.x
    ego.speed = vx
