from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

STATUS_TOPIC = "/ap/v1/status"
ODOMETRY_TOPIC = "/odometry"
SCAN_TOPIC = "/scan"
MAP_TOPIC = "/map"
CMD_VEL_TOPIC = "/ap/v1/cmd_vel"
PLANNED_PATH_TOPIC = "/planned_path"

MAP_FRAME = "map"
BASE_FRAME = "base_link"

MODE_SERVICE = "/ap/v1/mode_switch"
ARM_SERVICE = "/ap/v1/arm_motors"
TAKEOFF_SERVICE = "/ap/v1/experimental/takeoff"

SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, depth=10)
LATCHED_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, depth=1)
COMMAND_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, depth=1)
