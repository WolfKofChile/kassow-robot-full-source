import os


KORD_ROBOT_IP = os.getenv("KR810_KORD_ROBOT_IP", "192.168.38.1")
KORD_ROBOT_PORT = int(os.getenv("KR810_KORD_ROBOT_PORT", "7582"))
KORD_SESSION_ID = int(os.getenv("KR810_KORD_SESSION_ID", "1"))
