#!/usr/bin/env python

from six_dof_nav import *

if __name__ == '__main__':

    rospy.init_node('six_dof_filter_node')
    
    transform, fixed_frame, pose_filter  = six_dof_init(tf=False)

    if pose_filter is None:
        rospy.logerr("Could not initialize six_dof_filter_node.")
        rospy.signal_shutdown("Could not initialize six_dof_filter_node.")
        exit()

    msg_type, _1, _2 =rostopic.get_topic_class(rospy.resolve_name('raw_pose'), blocking=True)

    if isinstance(msg_type(), Pose):
        rospy.Subscriber(rospy.resolve_name('raw_pose'), Pose, lambda msg: pose_filter.update(msg))
    elif isinstance(msg_type(), Transform):
        rospy.Subscriber(rospy.resolve_name('raw_pose'), Transform, lambda msg: pose_filter.update(msg))
    elif isinstance(msg_type(), PoseStamped):
        rospy.Subscriber(rospy.resolve_name('raw_pose'), PoseStamped, lambda msg: pose_filter.update(msg.pose))
    elif isinstance(msg_type(), TransformStamped):
        rospy.Subscriber(rospy.resolve_name('raw_pose'), TransformStamped, lambda msg: pose_filter.update(msg.transform))
    else:
        rospy.logerr("Invalid incoming message type [{}].".format(msg_type))
        rospy.signal_shutdown("Invalid incoming message type [{}].".format(msg_type))    

    rospy.spin()
    