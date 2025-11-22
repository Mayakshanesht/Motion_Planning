import numpy as np
from typing import Optional, Tuple, List, Dict, Any
from .lanelet_map import LaneletMap
from .global_planner import astar_route, route_lane_function
from .behavior_planner import FSM, State
from .local_planner import plan_lattice
from .dynamic_bicycle_model import update_dynamics, stanley_steer
from .vehicles import Vehicle
from .utils import LANE_WIDTH, VEHICLE_LENGTH
from .visualization import save_frame

IDM_V0 = 25.0
IDM_A_MAX = 1.5
IDM_B = 3.0
IDM_S0 = 2.0
IDM_T = 1.5


def idm_acceleration(v, s_gap, v_lead, v0=IDM_V0, a_max=IDM_A_MAX, b=IDM_B, s0=IDM_S0, T=IDM_T, delta=4.0):
    v = max(v, 0.0)
    if s_gap <= 0.0:
        return -b
    free = (v / max(v0, 0.1))**delta
    if v_lead is None or np.isinf(s_gap):
        inter = 0.0
    else:
        dv = v - v_lead
        s_star = s0 + v*T + (v*dv)/(2.0*np.sqrt(a_max*b) + 1e-6)
        s_star = max(s0, s_star)
        inter = (s_star / s_gap)**2
    return a_max * (1.0 - free - inter)


def create_scenario(lmap: LaneletMap, num_vehicles: int, ego_lane: int, ego_s: float, ego_speed: float, seed: Optional[int] = None):
    if seed is not None:
        np.random.seed(seed)
    ego = Vehicle(x=float(ego_s), y=(ego_lane-1)*LANE_WIDTH, yaw=0.0, vx=float(ego_speed), vy=0.0, r=0.0, lane_index=float(ego_lane), is_ego=True)
    vehicles = [ego]
    for _ in range(num_vehicles):
        lane = int(np.random.randint(0, lmap.n_lanes))
        s = float(np.random.uniform(0.0, lmap.length))
        speed = float(np.random.uniform(8.0, 30.0))
        vehicles.append(Vehicle(x=s, y=(lane-1)*LANE_WIDTH, yaw=0.0, vx=speed, vy=0.0, r=0.0, lane_index=float(lane), is_ego=False))
    return vehicles, ego


def compute_front_gaps(vehicles: List[Vehicle], ego: Vehicle) -> Tuple[float, float, float, Optional[float]]:
    d_same = float('inf'); d_left = float('inf'); d_right = float('inf'); lead_speed = None
    ego_lane_disc = int(round(ego.lane_index))
    for v in vehicles:
        if v.is_ego: continue
        if v.x > ego.x:
            gap = v.x - ego.x
            lane_v = int(round(v.lane_index))
            if lane_v == ego_lane_disc and gap < d_same:
                d_same = gap; lead_speed = v.speed
            if lane_v == ego_lane_disc - 1 and gap < d_left:
                d_left = gap
            if lane_v == ego_lane_disc + 1 and gap < d_right:
                d_right = gap
    return d_same, d_left, d_right, lead_speed


def update_other_vehicles(vehicles: List[Vehicle], dt: float):
    lanes: Dict[int, List[Vehicle]] = {}
    for v in vehicles:
        if v.is_ego: continue
        lane_disc = int(round(v.lane_index))
        lanes.setdefault(lane_disc, []).append(v)
    for lane, vs in lanes.items():
        vs.sort(key=lambda v: v.x)
        for i, v in enumerate(vs):
            if i == len(vs)-1:
                s_gap = np.inf; v_lead = None
            else:
                lead = vs[i+1]
                s_gap = max(lead.x - v.x - VEHICLE_LENGTH, 0.1)
                v_lead = lead.speed
            a = np.clip(idm_acceleration(v.speed, s_gap, v_lead, v0=25.0), -4.0, 2.0)
            v.speed = max(0.0, v.speed + a*dt)
            v.x += v.speed * dt
            v.s = v.x
            v.y = (v.lane_index - 1) * LANE_WIDTH
            v.yaw = 0.0
        vs.sort(key=lambda v: v.x)
        for i in range(len(vs)-1):
            lead = vs[i+1]; foll = vs[i]
            if lead.x - foll.x < VEHICLE_LENGTH:
                foll.x = lead.x - VEHICLE_LENGTH
                foll.s = foll.x
                foll.speed = min(foll.speed, lead.speed)


def run_simulation(highway_length=500.0, num_vehicles=20, random_seed: Optional[int] = 0,
                   ego_start_lane=1, ego_goal_lane=2, ego_s_start=50.0, ego_s_goal=400.0,
                   ego_speed=20.0, sim_dt=0.1, sim_Tmax=50.0) -> Dict[str, Any]:
    lmap = LaneletMap(length=highway_length, segment_length=10.0, n_lanes=3)
    start_node = lmap.nearest_node(ego_start_lane, ego_s_start)
    goal_node = lmap.nearest_node(ego_goal_lane, ego_s_goal)
    global_path_nodes = astar_route(lmap, start_node, goal_node)
    route_fn = route_lane_function(lmap, global_path_nodes) if global_path_nodes else None

    vehicles, ego = create_scenario(lmap, num_vehicles, ego_start_lane, ego_s_start, ego_speed, seed=random_seed)
    fsm = FSM()

    times = []
    ego_xy = []
    ego_lane_hist = []
    ego_speed_hist = []
    behavior_hist = []
    frames: List[Any] = []

    t = 0.0; step = 0
    while t < sim_Tmax and ego.x < ego_s_goal:
        update_other_vehicles(vehicles, sim_dt)
        d_same, d_left, d_right, lead_speed = compute_front_gaps(vehicles, ego)

        lc_complete = False
        if fsm.lane_change_active and fsm.current_lc_target_lane is not None:
            if abs(ego.lane_index - fsm.current_lc_target_lane) < 0.05:
                ego.lane_index = float(fsm.current_lc_target_lane)
                lc_complete = True

        desired_lane_now = route_fn(ego.s) if route_fn else int(round(ego.lane_index))
        behavior_state = fsm.step(d_same, d_left, d_right, int(round(ego.lane_index)), desired_lane_now, lc_complete=lc_complete)

        local_path = plan_lattice(ego, behavior_state.name, vehicles, route_fn, dt=0.2)
        target_lane = fsm.current_lc_target_lane if fsm.lane_change_active and fsm.current_lc_target_lane is not None else local_path['target_lane']
        target_lane_center_y = (target_lane - 1) * LANE_WIDTH

        desired_v = 22.0 if behavior_state == State.CRUISE else 18.0
        if behavior_state == State.STOP: desired_v = 0.0
        if behavior_state == State.ACCELERATE: desired_v = 28.0
        if behavior_state in (State.LC_LEFT, State.LC_RIGHT): desired_v = 20.0
        s_gap = d_same if d_same < 1e6 else np.inf
        a_long = np.clip(idm_acceleration(ego.vx, s_gap, lead_speed, v0=desired_v), -4.0, 2.0)
        delta = stanley_steer(ego, target_lane_center_y)
        update_dynamics(ego, a_long, delta, sim_dt)
        ego.update_lane_from_y()

        times.append(t)
        ego_xy.append((ego.x, ego.y))
        ego_lane_hist.append(ego.lane_index)
        ego_speed_hist.append(ego.speed)
        behavior_hist.append(behavior_state.name)

        if step % 2 == 0:
            frames.append(save_frame(lmap, vehicles, global_path_nodes, ego_xy, local_path, behavior_state.name))

        t += sim_dt; step += 1

    return {
        'lmap': lmap,
        'global_path_nodes': global_path_nodes,
        'vehicles': vehicles,
        'times': np.array(times),
        'ego_xy': np.array(ego_xy),
        'ego_lane': np.array(ego_lane_hist),
        'ego_speed': np.array(ego_speed_hist),
        'behavior': behavior_hist,
        'frames': frames,
        'start_node': start_node,
        'goal_node': goal_node,
    }
