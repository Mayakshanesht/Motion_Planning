LANE_WIDTH = 3.7
VEHICLE_LENGTH = 4.5
VEHICLE_WIDTH = 2.0

from pathlib import Path
OutputsDir = Path(__file__).resolve().parents[1] / 'outputs'
OutputsDir.mkdir(parents=True, exist_ok=True)
