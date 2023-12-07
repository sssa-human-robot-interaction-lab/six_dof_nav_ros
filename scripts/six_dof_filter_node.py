#!/usr/bin/env python

from six_dof_nav import *

if __name__ == '__main__':
    
    transform, fixed_frame, pose_filter  = six_dof_init()

    rospy.Subscriber(rospy.resolve_name('raw_pose'), Pose, lambda msg: pose_filter.update(msg))

    rospy.spin()
    