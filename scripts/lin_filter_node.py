import rospy

from std_msgs.msg import Float64MultiArray

from six_dof_nav import lin_filter_init

def main():
  
  rospy.init_node('lin_filter_node')

  rospy.loginfo("Waiting for initial state...")

  initial_state : Float64MultiArray = rospy.wait_for_message(rospy.resolve_name('raw'), Float64MultiArray)

  if len(initial_state.data) == 0:
    rospy.logerr("Received empty initial state.")
    return

  rospy.loginfo("Received initial state (size {}).".format(len(initial_state.data)))

  lin_filter = lin_filter_init(initial_state.data)

  rospy.Subscriber(rospy.resolve_name('raw'), Float64MultiArray, callback=lambda msg: lin_filter.update(msg.data))

  rospy.spin()

if __name__ == '__main__':
  main()


