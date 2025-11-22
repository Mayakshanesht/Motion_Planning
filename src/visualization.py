import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from PIL import Image
from typing import List
from .utils import LANE_WIDTH, VEHICLE_LENGTH, VEHICLE_WIDTH, OutputsDir


def draw_lane_background(lmap, ax):
    for lane in range(lmap.n_lanes):
        y_center = (lane - 1) * LANE_WIDTH
        y_bottom = y_center - LANE_WIDTH / 2
        rect = Rectangle((0, y_bottom), lmap.length, LANE_WIDTH, facecolor='lightgray', alpha=0.2, edgecolor='none')
        ax.add_patch(rect)
        ax.axhline(y_center, color='gray', linestyle='--', linewidth=1, alpha=0.6)


def get_vehicle_corners(v):
    L, W = VEHICLE_LENGTH, VEHICLE_WIDTH
    yaw = getattr(v, 'yaw', 0.0)
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.array([[c, -s], [s, c]])
    corners_local = np.array([[-L / 2, -W / 2], [L / 2, -W / 2], [L / 2, W / 2], [-L / 2, W / 2]])
    rot = (R @ corners_local.T).T
    rot[:, 0] += v.x
    rot[:, 1] += v.y
    return rot


def draw_vehicle(ax, v):
    c = '#D55E00' if getattr(v, 'is_ego', False) else '#0077BB'
    corners = get_vehicle_corners(v)
    x_min, x_max = corners[:, 0].min(), corners[:, 0].max()
    y_min, y_max = corners[:, 1].min(), corners[:, 1].max()
    ax.add_patch(Rectangle((x_min, y_min), x_max - x_min, y_max - y_min, facecolor=c, edgecolor='k', alpha=0.9 if getattr(v, 'is_ego', False) else 0.7))


def draw_global_and_local(lmap, vehicles, global_path_nodes, ego_xy_hist, local_path, behavior, ax_global, ax_local):
    ax_global.clear(); ax_local.clear()
    draw_lane_background(lmap, ax_global)
    if global_path_nodes:
        xs = []; ys = []
        for node in global_path_nodes:
            x, y = lmap.node_to_xy(node); xs.append(x); ys.append(y)
        ax_global.plot(xs, ys, color='#0077BB', linewidth=3, label='Global route')
    if len(ego_xy_hist) > 1:
        xs_h = np.array([p[0] for p in ego_xy_hist])
        ys_h = np.array([p[1] for p in ego_xy_hist])
        ax_global.plot(xs_h, ys_h, color='black', linewidth=2.0, label='Ego history')
    if local_path is not None:
        x_l = local_path['x']; y_best = local_path['y']
        cands = local_path.get('candidates', []); best_idx = local_path.get('best_index')
        for i, cand in enumerate(cands):
            if best_idx is not None and i == best_idx: continue
            x_c = cand.get('x', x_l); y_c = cand.get('d', [])
            n = min(len(x_c), len(y_c))
            ax_global.plot(x_c[:n], y_c[:n], color='gray', linestyle='--', linewidth=1.0, alpha=0.6)
        ax_global.plot(x_l, y_best, color='#009E73', linestyle='--', linewidth=2, label='Local traj')
    for v in vehicles:
        draw_vehicle(ax_global, v)
    if behavior is not None:
        ax_global.text(0.02, 0.95, f"Behavior: {behavior}", transform=ax_global.transAxes, fontsize=11, va='top', ha='left', bbox=dict(boxstyle='round,pad=0.3', facecolor='white', alpha=0.8))
    ax_global.set_xlim(0, lmap.length)
    ax_global.set_ylim(-2 * LANE_WIDTH, (lmap.n_lanes - 1) * LANE_WIDTH + 2 * LANE_WIDTH)
    ax_global.set_xlabel('x (m)'); ax_global.set_ylabel('y (m)')
    ax_global.set_title('Global View'); ax_global.grid(True, alpha=0.3); ax_global.legend(loc='lower right', fontsize=8)

    if local_path is not None:
        x_l = local_path['x']; y_best = local_path['y']
        cands = local_path.get('candidates', []); best_idx = local_path.get('best_index')
        for i, cand in enumerate(cands):
            if best_idx is not None and i == best_idx: continue
            x_c = cand.get('x', x_l); y_c = cand.get('d', [])
            n = min(len(x_c), len(y_c))
            ax_local.plot(x_c[:n], y_c[:n], color='gray', linestyle='--', linewidth=1.0, alpha=0.6)
        ax_local.plot(x_l, y_best, color='#009E73', linewidth=3, label='Local traj')
        ax_local.scatter(x_l[0], y_best[0], c='#D55E00', s=60, label='Start')
        x0 = x_l[0]
        xs_local = np.linspace(x0 - 10, x0 + 60, 100)
        for lane in range(lmap.n_lanes):
            y_c = (lane - 1) * LANE_WIDTH
            ax_local.plot(xs_local, np.ones_like(xs_local) * y_c, '--', color='gray', alpha=0.5, linewidth=1)
        ax_local.set_xlabel('x (m)'); ax_local.set_ylabel('y (m)')
        ax_local.set_title('Local Planned Trajectories (Zoomed)')
        ax_local.grid(True, alpha=0.3); ax_local.legend(fontsize=8)
        ax_local.set_xlim(x0 - 5, x0 + 60)
        y0 = y_best[0]
        ax_local.set_ylim(y0 - 2 * LANE_WIDTH, y0 + 2 * LANE_WIDTH)
        ax_local.set_aspect('equal', 'box')


def save_frame(lmap, vehicles, global_path_nodes, ego_xy_hist, local_path, behavior):
    fig, (ax0, ax1) = plt.subplots(1, 2, figsize=(18, 6))
    draw_global_and_local(lmap, vehicles, global_path_nodes, ego_xy_hist, local_path, behavior, ax0, ax1)
    fig.tight_layout(); fig.canvas.draw()
    img = np.asarray(fig.canvas.renderer.buffer_rgba())
    pil = Image.fromarray(img)
    plt.close(fig)
    return pil


def save_gif(frames: List[Image.Image], fps=10):
    if not frames:
        return ''
    path = (OutputsDir / 'highway_sim.gif').as_posix()
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=int(1000 / fps), loop=0)
    return path
