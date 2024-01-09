import rospy

from sensor_msgs.msg import JointState

from six_dof_nav import lin_filter_init

def main():
  
  rospy.init_node('lin_filter_node')

  rospy.loginfo("Waiting for initial state...")

  initial_state : JointState = rospy.wait_for_message(rospy.resolve_name('raw'), JointState)

  if len(initial_state.position) == 0:
    rospy.logerr("Received empty initial state.")
    return

  rospy.loginfo("Received initial state (size {}).".format(len(initial_state.position)))

  lin_filter = lin_filter_init(initial_state, JointState)

  rospy.Subscriber(rospy.resolve_name('raw'), JointState, callback=lambda msg: lin_filter.update(msg.position))

  rospy.spin()

if __name__ == '__main__':
  main()


