SYSTEM_STATE_TOPIC = "/kr/system/state"
JOINT_STATE_TOPIC = "/joint_states"
JOG_TOPIC = "/kr/motion/jog_joint"
# Cartesian jog (S5): kr_msgs/JogLinear {vel[3] mm/s, rot[3] deg/s} in the
# jogging frame chosen by SelectJoggingFrame (WORLD=0, BASE=1, TCP=2).
JOG_LINEAR_TOPIC = "/kr/motion/jog_linear"
SELECT_JOGGING_FRAME_SERVICE = "/kr/motion/select_jogging_frame"
JOGGING_FRAME_BASE = 1
MOVE_JOINT_SERVICE = "/kr/motion/move_joint"
MOVE_LINEAR_SERVICE = "/kr/motion/move_linear"
DIGITAL_OUTPUT_SERVICE = "/kr/iob/set_digital_output"
