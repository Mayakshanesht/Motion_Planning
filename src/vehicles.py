from dataclasses import dataclass
from .utils import LANE_WIDTH

@dataclass
class Vehicle:
    x: float
    y: float
    yaw: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    r: float = 0.0
    lane_index: float = 1.0
    is_ego: bool = False

    @property
    def speed(self):
        return self.vx
    @speed.setter
    def speed(self, v):
        self.vx = max(0.0, v)
    @property
    def s(self):
        return self.x
    @s.setter
    def s(self, val):
        self.x = val

    def update_lane_from_y(self):
        self.lane_index = max(0.0, min(2.0, 1 + self.y / LANE_WIDTH))
