#!/usr/bin/env python

import copy
import typing
import numpy
import transformations as ts
from threading import Lock

from geometry_msgs.msg import Pose, Transform

from dynamic_reconfigure.server import Server
from six_dof_nav.cfg import SixDofFilterConfig

class SixDofFilter:

    __lock = Lock()

    def __init__(self, initial_state: typing.Union[Pose, Transform], step : float = 0.01):

        if not isinstance(step, float):
            raise TypeError("step must be of type float")
        elif step <= 0:
            raise ValueError("step must be greater than zero")
        self.__step = step

        if isinstance(initial_state, Pose):
            self.__p = numpy.array([initial_state.position.x, initial_state.position.y, initial_state.position.z])
            self.__q = numpy.array([initial_state.orientation.w, initial_state.orientation.x, initial_state.orientation.y, initial_state.orientation.z])
        elif isinstance(initial_state, Transform):
            self.__p = numpy.array([initial_state.translation.x, initial_state.translation.y, initial_state.translation.z])
            self.__q = numpy.array([initial_state.rotation.w, initial_state.rotation.x, initial_state.rotation.y, initial_state.rotation.z])
        else:
            raise TypeError("pose must be of type Pose or Transform")
        
        self.__p_des = copy.deepcopy(self.__p)
        self.__q_des = copy.deepcopy(self.__q)

        Server(SixDofFilterConfig, self.__config)
    
    def __config(self, config, level):
        self.__step = config['step']
        return config
        
    def update(self, pose: typing.Union[Pose, Transform]):
        
        if isinstance(pose, Pose):
            self.__p_des = numpy.array([pose.position.x, pose.position.y, pose.position.z])
            self.__q_des = numpy.array([pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z])
        elif isinstance(pose, Transform):
            self.__p_des = numpy.array([pose.translation.x, pose.translation.y, pose.translation.z])
            self.__q_des = numpy.array([pose.rotation.w, pose.rotation.x, pose.rotation.y, pose.rotation.z])
        else:
            raise TypeError("pose must be of type Pose or Transform")
        
    @property
    def pose(self) -> Pose:
        p = Pose()
        p.position.x = self.__p[0]
        p.position.y = self.__p[1]
        p.position.z = self.__p[2]
        p.orientation.w = self.__q[0]
        p.orientation.x = self.__q[1]
        p.orientation.y = self.__q[2]
        p.orientation.z = self.__q[3]
        return p
    
    @property
    def transform(self) -> Transform:
        t = Transform()
        t.translation.x = self.__p[0]
        t.translation.y = self.__p[1]
        t.translation.z = self.__p[2]
        t.rotation.w = self.__q[0]
        t.rotation.x = self.__q[1]
        t.rotation.y = self.__q[2]
        t.rotation.z = self.__q[3]
        return t
    
    def spin_once(self):

        self.__lock.acquire()
        self.__p += (self.__p_des - self.__p) * self.__step
        self.__q = ts.quaternion_slerp(self.__q, self.__q_des, self.__step)
        self.__lock.release()