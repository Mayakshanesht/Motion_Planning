from dataclasses import dataclass
from enum import Enum, auto

class State(Enum):
    CRUISE = auto()
    FOLLOW = auto()
    STOP = auto()
    ACCELERATE = auto()
    LC_LEFT = auto()
    LC_RIGHT = auto()

SAFE_FOLLOW_DIST = 25.0
SAFE_LANECHANGE_DIST = 30.0

@dataclass
class FSM:
    state: State = State.CRUISE
    lane_change_active: bool = False
    current_lc_target_lane: int | None = None

    def step(self, d_same: float, d_left: float, d_right: float, lane: int, desired_lane: int, lc_complete: bool = False) -> State:
        if self.lane_change_active and self.state in (State.LC_LEFT, State.LC_RIGHT):
            if lc_complete:
                self.lane_change_active = False
                self.current_lc_target_lane = None
                self.state = State.CRUISE
            return self.state

        candidates = [State.CRUISE, State.FOLLOW, State.STOP, State.ACCELERATE, State.LC_LEFT, State.LC_RIGHT]
        best = self.state
        best_cost = 1e9
        for nxt in candidates:
            c = self._transition_cost(self.state, nxt, d_same, d_left, d_right, lane, desired_lane)
            if c < best_cost:
                best = nxt
                best_cost = c
        self.state = best

        if self.state == State.LC_LEFT and lane > 0:
            self.lane_change_active = True
            self.current_lc_target_lane = lane - 1
        if self.state == State.LC_RIGHT and lane < 2:
            self.lane_change_active = True
            self.current_lc_target_lane = lane + 1
        return self.state

    def _transition_cost(self, cur, nxt, d_same, d_left, d_right, lane, desired_lane):
        cost = 1.0 if cur == nxt else 1.5
        if d_same < 5.0 and nxt != State.STOP:
            cost += 50.0
        if nxt == State.FOLLOW:
            cost += 0.0 if d_same < SAFE_FOLLOW_DIST else 5.0
        if nxt == State.CRUISE and d_same < SAFE_FOLLOW_DIST:
            cost += 10.0
        if nxt == State.ACCELERATE and d_same < SAFE_FOLLOW_DIST:
            cost += 20.0
        if nxt == State.LC_LEFT:
            if lane == 0:
                cost += 100.0
            if d_left < SAFE_LANECHANGE_DIST:
                cost += 30.0
            if lane > desired_lane:
                cost -= 3.0
        if nxt == State.LC_RIGHT:
            if lane == 2:
                cost += 100.0
            if d_right < SAFE_LANECHANGE_DIST:
                cost += 30.0
            if lane < desired_lane:
                cost -= 3.0
        return cost
