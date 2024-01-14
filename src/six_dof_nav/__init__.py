import rospy, tf2_ros, rostopic

from std_msgs.msg import Header, Float64MultiArray
from geometry_msgs.msg import Pose, PoseStamped
from geometry_msgs.msg import Transform, TransformStamped

from sensor_msgs.msg import JointState

from six_dof_nav.six_dof_filter import SixDofFilter
from six_dof_nav.lin_filter import LinFilter
from six_dof_nav.six_dof_marker import make_6dof_marker


def lin_filter_init(initial_state, msg_type = Float64MultiArray):

    rate_hz = rospy.get_param('~rate', 100)
    period = rospy.get_param('~period', 0.3)
    residual = rospy.get_param('~residual', 0.1)

    publisher = rospy.Publisher(rospy.resolve_name('filtered'), msg_type, queue_size=1)
    if msg_type == Float64MultiArray:
        lin_filter = LinFilter(initial_state, 1/rate_hz, period, residual)
        rospy.Timer(rospy.Duration(1/rate_hz), lambda event: publisher.publish(
            msg_type(
                data=lin_filter.data
                )))
    elif msg_type == JointState:
        lin_filter = LinFilter(initial_state.position, 1/rate_hz, period, residual)
        rospy.Timer(rospy.Duration(1/rate_hz), lambda event: publisher.publish(
            msg_type(
                header=Header(stamp=rospy.Time.now()),
                name=initial_state.name, 
                position=lin_filter.data
                )))
    else:
        rospy.signal_shutdown("Invalid message type [{}].".format(msg_type))

    rospy.Timer(rospy.Duration(1/rate_hz), lambda event: lin_filter.spin_once())
    return lin_filter

def six_dof_init(tf = True):
    
    rospy.init_node('six_dof_marker_node')

    rate_hz = rospy.get_param('~rate', 100)
    period = rospy.get_param('~period', 0.3)
    residual = rospy.get_param('~residual', 0.1)
    spawn_frame = rospy.get_param('~spawn_frame', True)

    if rospy.get_param('~tf', True) and tf:

        if not rospy.has_param(rospy.resolve_name('fixed_frame')):
            rospy.signal_shutdown("Could not find parameter 'fixed_frame'.")
        else:
            fixed_frame = rospy.get_param(rospy.resolve_name('fixed_frame'))
            rospy.loginfo("Fixed frame: " + fixed_frame)

        if not rospy.has_param('~end_effector'):
            if not rospy.has_param(rospy.resolve_name('end_effector')):
                rospy.signal_shutdown("Could not find parameter 'end_effector'.")
            else:
                end_effector = rospy.get_param(rospy.resolve_name('end_effector'))
        else:
            end_effector = rospy.get_param('~end_effector')
        rospy.loginfo("End effector: " + end_effector)

        buffer = tf2_ros.Buffer()
        tf2_ros.TransformListener(buffer)
        if not buffer.can_transform(fixed_frame, end_effector, rospy.Time(0)):
            rospy.logwarn("Waiting for transform '{}'-'{}' to become available (30 sec).".format(fixed_frame, end_effector))
        try:
            transform = buffer.lookup_transform(fixed_frame, end_effector, rospy.Time(0), rospy.Duration(30.0)).transform
            rospy.loginfo("Received transform '{}'-'{}'.".format(fixed_frame, end_effector))
        except:
            rospy.logerr("Could not find transform '{}'-'{}'.".format(fixed_frame, end_effector))
            return None, None, None
        
        msg_type = TransformStamped

    else:

        msg_type, _1, _2 = rostopic.get_topic_class(rospy.resolve_name('raw_pose'), blocking=True)
        rospy.logwarn("Waiting for intial raw pose to become available ({})".format(msg_type.__name__))
        msg = rospy.wait_for_message(rospy.resolve_name('raw_pose'), msg_type)

        fixed_frame = 'map'
        end_effector = 'end_effector'

        if isinstance(msg, Pose):
            transform = Transform(
                translation=msg.position,
                rotation=msg.orientation
            )
        elif isinstance(msg, Transform):
            transform = msg
        elif isinstance(msg, PoseStamped):
            fixed_frame = msg.header.frame_id
            transform = Transform(
                translation=msg.pose.position,
                rotation=msg.pose.orientation
            )
        elif isinstance(msg, TransformStamped):
            fixed_frame = msg.header.frame_id
            end_effector = msg.child_frame_id
            transform = msg.transform
    
    pose_filter = SixDofFilter(transform, 1/rate_hz, residual, period, fixed_frame, end_effector)

    rospy.Timer(rospy.Duration(1/rate_hz), lambda event: pose_filter.spin_once())
    if isinstance(msg_type(), Pose):
        publisher = rospy.Publisher(rospy.resolve_name('filtered_pose'), Pose, queue_size=1)
        rospy.Timer(rospy.Duration(1/rate_hz), lambda event: publisher.publish(pose_filter.pose))
    elif isinstance(msg_type(), Transform):
        publisher = rospy.Publisher(rospy.resolve_name('filtered_pose'), Transform, queue_size=1)
        rospy.Timer(rospy.Duration(1/rate_hz), lambda event: publisher.publish(pose_filter.transform))
    elif isinstance(msg_type(), PoseStamped):
        publisher = rospy.Publisher(rospy.resolve_name('filtered_pose'), PoseStamped, queue_size=1)
        rospy.Timer(rospy.Duration(1/rate_hz), lambda event: publisher.publish(pose_filter.pose_stamped))
    elif isinstance(msg_type(), TransformStamped):
        publisher = rospy.Publisher(rospy.resolve_name('filtered_pose'), TransformStamped, queue_size=1)
        rospy.Timer(rospy.Duration(1/rate_hz), lambda event: publisher.publish(pose_filter.transform_stamped))
    else:
        rospy.logerr("Invalid message type [{}].".format(msg_type))
        rospy.signal_shutdown("Invalid message type [{}].".format(msg_type))
    
    rospy.loginfo("Publishing filtered pose as '{}'.".format(msg_type.__name__))

    if spawn_frame:
        broadcaster = tf2_ros.TransformBroadcaster()
        rospy.Timer(rospy.Duration(1/rate_hz), lambda event: broadcaster.sendTransform(TransformStamped(
            Header(stamp=rospy.Time.now(), frame_id=fixed_frame),
            end_effector + '_filtered',
            pose_filter.transform
        )))
        rospy.loginfo("Broadcasting filtered transform {}-{}.".format(fixed_frame, end_effector + '_filtered'))

    return transform, fixed_frame, pose_filter