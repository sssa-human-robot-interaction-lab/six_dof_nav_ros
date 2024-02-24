#!/usr/bin/env python

from six_dof_nav import *

from visualization_msgs.msg import InteractiveMarkerControl
from interactive_markers.interactive_marker_server import InteractiveMarkerServer

if __name__ == '__main__':

    rospy.init_node('six_dof_marker_node')
    
    transform, fixed_frame, pose_filter  = six_dof_init()

    if pose_filter is None:
        rospy.logerr("Could not initialize six_dof_filter_node.")
        rospy.signal_shutdown("Could not initialize six_dof_filter_node.")
        exit()

    server = InteractiveMarkerServer(rospy.get_name(), "") 
    int_marker = make_6dof_marker(False, InteractiveMarkerControl.MOVE_3D, transform, True, fixed_frame)
    server.insert(int_marker, lambda feedback: pose_filter.update(feedback.pose))
    server.applyChanges()

    rospy.spin()
    