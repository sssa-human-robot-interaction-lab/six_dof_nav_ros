import rospy, tf2_ros, rostopic

from std_msgs.msg import Header, Float64MultiArray
from geometry_msgs.msg import Pose, PoseStamped
from geometry_msgs.msg import Transform, TransformStamped

from sensor_msgs.msg import JointState
from std_srvs.srv import Empty

from six_dof_nav.six_dof_filter import SixDofFilter
from six_dof_nav.lin_filter import LinFilter
from six_dof_nav.six_dof_marker import make_6dof_marker

__TF_WAITS__ = 20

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

def six_dof_init(server = None, tf = True):
    
    rate_hz = rospy.get_param('~rate', 100)
    period = rospy.get_param('~period', 0.3)
    residual = rospy.get_param('~residual', 0.1)
    pose_real = rospy.get_param('~pose_real', False)
    spawn_frame = rospy.get_param('~spawn_frame', True)
    msg_type = eval(rospy.get_param('~msg_type', 'TransformStamped'))

    if not rospy.has_param(rospy.resolve_name('fixed_frame')):
        fixed_frame = rospy.get_param('~fixed_frame', 'map')
    else:
        fixed_frame = rospy.get_param(rospy.resolve_name('fixed_frame'))
    rospy.loginfo("Fixed frame: " + fixed_frame)

    if not rospy.has_param(rospy.resolve_name('marker_frame')):
        marker_frame = rospy.get_param('~marker_frame', 'marker_frame')
    else:
        marker_frame = rospy.get_param(rospy.resolve_name('marker_frame'))
    rospy.loginfo("Marker frame: " + marker_frame)

    if rospy.get_param('~tf', True) and tf:

        buffer = tf2_ros.Buffer()
        tf2_ros.TransformListener(buffer)
        if not buffer.can_transform(fixed_frame, marker_frame, rospy.Time(0), rospy.Duration(1.0)):
            rospy.logwarn("Waiting for transform '{}'-'{}' to become available (60 sec).".format(fixed_frame, marker_frame))
        for n in range(__TF_WAITS__):
            if rospy.is_shutdown():
                return None, None, None
            try:
                transform = buffer.lookup_transform(fixed_frame, marker_frame, rospy.Time(0), rospy.Duration(3.0)).transform
                rospy.loginfo("Received transform '{}'-'{}'.".format(fixed_frame, marker_frame))
                break
            except:
                if n == __TF_WAITS__ - 1:
                    rospy.logerr("Could not find transform '{}'-'{}'.".format(fixed_frame, marker_frame))
                    return None, None, None
                
    else:

        msg_type, _1, _2 = rostopic.get_topic_class(rospy.resolve_name('raw_pose'), blocking=True)
        rospy.logwarn("Waiting for intial raw pose to become available ({})".format(msg_type.__name__))
        msg = rospy.wait_for_message(rospy.resolve_name('raw_pose'), msg_type)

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
            marker_frame = msg.child_frame_id
            transform = msg.transform
    
    pose_filter = SixDofFilter(transform, 1/rate_hz, residual, period, fixed_frame, marker_frame)

    if rospy.get_param('~tf', True) and tf:
        def reset_filter(req):
            pose_filter.reset(buffer.lookup_transform(fixed_frame, marker_frame, rospy.Time(0)).transform)
            if server is not None:
                server.doSetPose(None, pose_filter.name, pose_filter.pose, pose_filter.pose_stamped.header)
                server.applyChanges()
            return []
        rospy.Service('~reset_filter', Empty, reset_filter)

    if pose_real:
        rospy.Timer(rospy.Duration(1/rate_hz), lambda event: pose_filter.spin_once(
            buffer.lookup_transform(fixed_frame, marker_frame, rospy.Time(0)).transform
        ))
    else:
        rospy.Timer(rospy.Duration(1/rate_hz), lambda event: pose_filter.spin_once())
    if isinstance(msg_type(), Pose):
        publisher = rospy.Publisher(rospy.resolve_name('filtered_pose'), Pose, queue_size=1)
        rospy.Timer(rospy.Duration(1/rate_hz), lambda event: publisher.publish(pose_filter.pose) if not rospy.is_shutdown() else None)
    elif isinstance(msg_type(), Transform):
        publisher = rospy.Publisher(rospy.resolve_name('filtered_pose'), Transform, queue_size=1)
        rospy.Timer(rospy.Duration(1/rate_hz), lambda event: publisher.publish(pose_filter.transform) if not rospy.is_shutdown() else None)
    elif isinstance(msg_type(), PoseStamped):
        publisher = rospy.Publisher(rospy.resolve_name('filtered_pose'), PoseStamped, queue_size=1)
        rospy.Timer(rospy.Duration(1/rate_hz), lambda event: publisher.publish(pose_filter.pose_stamped) if not rospy.is_shutdown() else None)
    elif isinstance(msg_type(), TransformStamped):
        publisher = rospy.Publisher(rospy.resolve_name('filtered_pose'), TransformStamped, queue_size=1)
        rospy.Timer(rospy.Duration(1/rate_hz), lambda event: publisher.publish(pose_filter.transform_stamped) if not rospy.is_shutdown() else None)
    else:
        rospy.logerr("Invalid message type [{}].".format(msg_type))
        rospy.signal_shutdown("Invalid message type [{}].".format(msg_type))
    
    rospy.loginfo("Publishing filtered pose as '{}'.".format(msg_type.__name__))

    if spawn_frame:
        broadcaster = tf2_ros.TransformBroadcaster()
        rospy.Timer(rospy.Duration(1/rate_hz), lambda event: broadcaster.sendTransform(TransformStamped(
            Header(stamp=rospy.Time.now(), frame_id=fixed_frame),
            marker_frame + '_filtered',
            pose_filter.transform
        )) if not rospy.is_shutdown() else None)
        rospy.loginfo("Broadcasting filtered transform {}-{}.".format(fixed_frame, marker_frame + '_filtered'))

    return transform, fixed_frame, pose_filter