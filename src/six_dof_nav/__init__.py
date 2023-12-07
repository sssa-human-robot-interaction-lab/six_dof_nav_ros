import rospy, tf2_ros

from geometry_msgs.msg import Pose, Transform

from .six_dof_filter import SixDofFilter
from .six_dof_marker import make_6dof_marker

def six_dof_init(tf = True):
    
    rospy.init_node('six_dof_marker_node')

    rate_hz = rospy.get_param('~rate', 100)
    period = rospy.get_param('~period', 0.3)
    residual = rospy.get_param('~residual', 0.1)

    if rospy.get_param('~tf', True) and tf:

        if not rospy.has_param(rospy.resolve_name('fixed_frame')):
            rospy.signal_shutdown("Could not find parameter 'fixed_frame'.")
        if not rospy.has_param(rospy.resolve_name('end_effector')):
            rospy.signal_shutdown("Could not find parameter 'end_effector'.")
    
        fixed_frame = rospy.get_param(rospy.resolve_name('fixed_frame'))
        end_effector = rospy.get_param(rospy.resolve_name('end_effector'))

        buffer = tf2_ros.Buffer()
        tf2_ros.TransformListener(buffer)
        try:
            transform = buffer.lookup_transform(fixed_frame, end_effector, rospy.Time(0), rospy.Duration(10.0)).transform
        except:
            rospy.signal_shutdown("Could not find transform from " + fixed_frame + " to " + end_effector + ".")
    
    else:
        
        fixed_frame = 'map'
        transform = Transform()
        transform.rotation.w = 1.0

    publisher = rospy.Publisher(rospy.resolve_name('filtered_pose'), Pose, queue_size=1)
    pose_filter = SixDofFilter(transform, 1/rate_hz, period, residual)

    rospy.Timer(rospy.Duration(1/rate_hz), lambda event: pose_filter.spin_once())
    rospy.Timer(rospy.Duration(1/rate_hz), lambda event: publisher.publish(pose_filter.pose))

    return transform, fixed_frame, pose_filter