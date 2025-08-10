import os

ROOT_DIR = os.path.abspath(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # catkin_ws/

MARKER_IMG_PATH = os.path.join(ROOT_DIR, "imgs", "marker.png")

MAX_DISTANCE = 5.0
MAX_ANGLE = 360.0
