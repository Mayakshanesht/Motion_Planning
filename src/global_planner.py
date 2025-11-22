import heapq
from typing import List, Tuple, Optional
from .lanelet_map import LaneletMap

def heuristic(n1: Tuple[int,int], n2: Tuple[int,int]) -> float:
    (l1, s1) = n1; (l2, s2) = n2
    return abs(s2 - s1) + 0.5*abs(l2 - l1)

def astar_route(lmap: LaneletMap, start_node: Tuple[int,int], goal_node: Tuple[int,int]) -> List[Tuple[int,int]]:
    G = lmap.G
    open_set = []
    heapq.heappush(open_set, (0.0, start_node))
    came_from = {}
    g = {start_node: 0.0}
    seen = set()
    while open_set:
        _, cur = heapq.heappop(open_set)
        if cur in seen:
            continue
        seen.add(cur)
        if cur == goal_node:
            path = []
            while cur in came_from:
                path.append(cur)
                cur = came_from[cur]
            path.append(start_node)
            return path[::-1]
        for nbr in G.successors(cur):
            cost = G.edges[cur, nbr]['cost']
            tg = g[cur] + cost
            if tg < g.get(nbr, 1e9):
                g[nbr] = tg
                came_from[nbr] = cur
                f = tg + heuristic(nbr, goal_node)
                heapq.heappush(open_set, (f, nbr))
    return []

def route_lane_function(lmap: LaneletMap, nodes: List[Tuple[int,int]]) -> Optional[callable]:
    if not nodes:
        return None
    seg_to_lane = {seg: lane for lane, seg in nodes}
    def desired_lane(s: float) -> int:
        seg_idx = int(min(max(s // lmap.segment_length, 0), lmap.n_segments-1))
        return seg_to_lane.get(seg_idx, seg_to_lane.get(0, 1))
    return desired_lane
