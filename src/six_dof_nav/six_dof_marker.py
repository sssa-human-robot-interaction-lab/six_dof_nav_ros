#!/usr/bin/env python

import copy

from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, Marker

def make_sphere(msg, scale=0.1):
    marker = Marker()
    marker.type = Marker.SPHERE
    marker.scale.x = scale
    marker.scale.y = scale
    marker.scale.z = scale
    marker.color.r = 0.5
    marker.color.g = 0.5
    marker.color.b = 0.5
    marker.color.a = 0.5
    return marker

def make_sphere_control(msg, scale=0.1):
    control = InteractiveMarkerControl()
    control.always_visible = True
    control.markers.append(make_sphere(msg, scale))
    msg.controls.append(control)
    return msg.controls[-1]

def make_6dof_marker(fixed, interaction_mode, transform, show_6dof, fixed_frame, scale=0.2):
    int_marker = InteractiveMarker()
    int_marker.pose.position.x = transform.translation.x
    int_marker.pose.position.y = transform.translation.y
    int_marker.pose.position.z = transform.translation.z
    int_marker.pose.orientation.x = transform.rotation.x
    int_marker.pose.orientation.y = transform.rotation.y
    int_marker.pose.orientation.z = transform.rotation.z
    int_marker.pose.orientation.w = transform.rotation.w
    int_marker.header.frame_id = fixed_frame
    int_marker.scale = scale

    make_sphere_control(int_marker, scale/2.0)
    int_marker.controls[0].interaction_mode = interaction_mode

    control = InteractiveMarkerControl()

    if fixed:
        int_marker.name += "_fixed"
        int_marker.description += "\n(fixed orientation)"
        control.orientation_mode = InteractiveMarkerControl.FIXED

    if interaction_mode != InteractiveMarkerControl.NONE:
        mode_text = ""
        if interaction_mode == InteractiveMarkerControl.MOVE_3D:
            mode_text = "MOVE_3D"
        elif interaction_mode == InteractiveMarkerControl.ROTATE_3D:
            mode_text = "ROTATE_3D"
        elif interaction_mode == InteractiveMarkerControl.MOVE_ROTATE_3D:
            mode_text = "MOVE_ROTATE_3D"

    if show_6dof:
        control.orientation.w = 1
        control.orientation.x = 1
        control.orientation.y = 0
        control.orientation.z = 0
        control.name = "rotate_x"
        control.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
        int_marker.controls.append(copy.deepcopy(control))
        control.name = "move_x"
        control.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
        int_marker.controls.append(copy.deepcopy(control))

        control.orientation.w = 1
        control.orientation.x = 0
        control.orientation.y = 1
        control.orientation.z = 0
        control.name = "rotate_z"
        control.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
        int_marker.controls.append(copy.deepcopy(control))
        control.name = "move_z"
        control.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
        int_marker.controls.append(copy.deepcopy(control))

        control.orientation.w = 1
        control.orientation.x = 0
        control.orientation.y = 0
        control.orientation.z = 1
        control.name = "rotate_y"
        control.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
        int_marker.controls.append(copy.deepcopy(control))
        control.name = "move_y"
        control.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
        int_marker.controls.append(copy.deepcopy(control))

    return int_marker
