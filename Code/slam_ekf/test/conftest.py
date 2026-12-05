"""Let the tests import slam_ekf from the source tree (no colcon build or sourced workspace needed)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
