import numpy as np
import networkx as nx
from .utils import LANE_WIDTH

class LaneletMap:
    def __init__(self, length=500.0, segment_length=10.0, n_lanes=3):
        self.length = float(length)
        self.segment_length = float(segment_length)
        self.n_lanes = int(n_lanes)
        self.n_segments = int(self.length // self.segment_length)
        self.segment_centers = np.arange(self.n_segments) * self.segment_length + self.segment_length/2.0
        self.G = nx.DiGraph()
        # nodes
        for lane in range(self.n_lanes):
            for seg in range(self.n_segments):
                self.G.add_node((lane, seg))
        # edges (forward + diagonal for lane change)
        for lane in range(self.n_lanes):
            for seg in range(self.n_segments-1):
                self.G.add_edge((lane, seg), (lane, seg+1), cost=1.0)
                if lane > 0:
                    self.G.add_edge((lane, seg), (lane-1, seg+1), cost=1.5)
                if lane < self.n_lanes-1:
                    self.G.add_edge((lane, seg), (lane+1, seg+1), cost=1.5)

    def lane_center_y(self, lane:int) -> float:
        return (lane - 1) * LANE_WIDTH

    def lane_at_position(self, x:float, y:float) -> int:
        lane = int(round(1 + y / LANE_WIDTH))
        return max(0, min(self.n_lanes-1, lane))

    def nearest_node(self, lane:int, s:float):
        seg_idx = int(np.clip(s // self.segment_length, 0, self.n_segments-1))
        return (int(lane), int(seg_idx))

    def node_to_xy(self, node):
        lane, seg = node
        x = float(self.segment_centers[seg])
        y = float(self.lane_center_y(lane))
        return x, y
