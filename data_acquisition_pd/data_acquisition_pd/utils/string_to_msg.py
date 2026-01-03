from std_msgs.msg import String
from geometry_msgs.msg import Pose, PoseStamped, Twist
from sensor_msgs.msg import JointState, Image
from tf2_msgs.msg import TFMessage

STRING_MSG_TYPE_TO_TYPE = {
    "String": String,
    "Pose": Pose,
    "PoseStamped": PoseStamped,
    "JointState": JointState,
    "TFMessage": TFMessage,
    "Image": Image,
    "Twist": Twist
}
