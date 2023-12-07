#!/usr/bin/env python

import rospy
import tf2_ros

from geometry_msgs.msg import Pose
from visualization_msgs.msg import InteractiveMarkerControl

from interactive_markers.interactive_marker_server import InteractiveMarkerServer

from six_dof_nav import *

if __name__ == '__main__':
    
    rospy.init_node('six_dof_marker_node')

    if not rospy.has_param(rospy.resolve_name('fixed_frame')):
        rospy.signal_shutdown("Could not find parameter 'fixed_frame'.")
    if not rospy.has_param(rospy.resolve_name('end_effector')):
        rospy.signal_shutdown("Could not find parameter 'end_effector'.")
    
    fixed_frame = rospy.get_param(rospy.resolve_name('fixed_frame'))
    end_effector = rospy.get_param(rospy.resolve_name('end_effector'))
    pub = rospy.Publisher(rospy.resolve_name('target_pose'), Pose, queue_size=1)
    server = InteractiveMarkerServer(rospy.resolve_name('six_dof_marker'), "")

    buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(buffer)
    try:
        transform = buffer.lookup_transform(fixed_frame, end_effector, rospy.Time(0), rospy.Duration(10.0)).transform
    except:
        rospy.signal_shutdown("Could not find transform from " + fixed_frame + " to " + end_effector + ".")
        
    pose_filter = SixDofFilter(transform)
    int_marker = make_6dof_marker(False, InteractiveMarkerControl.MOVE_3D, transform, True, fixed_frame)
    server.insert(int_marker, lambda feedback: pose_filter.update(feedback.pose))
    server.applyChanges()

    rate = rospy.Rate(100)
    while not rospy.is_shutdown():
        pose_filter.spin_once()
        pub.publish(pose_filter.pose)
        rate.sleep()

    server = None
    rospy.loginfo('bye!')