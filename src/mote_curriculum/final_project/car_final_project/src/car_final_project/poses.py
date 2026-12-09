from geometry_msgs.msg import Pose, Quaternion
from tf.transformations import quaternion_from_euler
from hw5_pkg.map_geometry import yaw as quaternion_to_angle


def particle_to_pose(state):
    pose = Pose()
    pose.position.x, pose.position.y = state[:2]
    pose.orientation = Quaternion(*quaternion_from_euler(0, 0, state[2]))
    return pose
