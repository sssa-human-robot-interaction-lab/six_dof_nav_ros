#!/usr/bin/env python

import copy
import typing
import numpy
import transformations as ts
from threading import Lock

from geometry_msgs.msg import Pose, PoseStamped
from geometry_msgs.msg import Transform, TransformStamped

from dynamic_reconfigure.server import Server
from six_dof_nav.cfg import LinFilterConfig

class SixDofFilter:

    __lock = Lock()

    def __init__(self, initial_state: typing.Union[Pose, Transform], time_step : float = 0.01, residual : float = 0.05, period : float = 0.2, fixed_frame : str = 'map', end_effector : str = ''):


        if not isinstance(time_step, float):
            raise TypeError("time_step must be of type float")
        if time_step <= 0 or time_step > period:
            raise ValueError("time_step must be greater than zero and reasonabily less than period")
        self.__time_step = time_step       

        self.residual = residual
        self.period = period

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
        self.__p_real = copy.deepcopy(self.__p)
        self.__q_real = copy.deepcopy(self.__q)

        Server(LinFilterConfig, self.__config)

        if not isinstance(fixed_frame, str):
            raise TypeError("fixed_frame must be of type str")
        self.__fixed_frame = fixed_frame

        if not isinstance(end_effector, str):
            raise TypeError("end_effector must be of type str")
        self.__end_effector = end_effector
    
    @property
    def residual(self):
        return
    
    @residual.setter
    def residual(self, residual: float):
        if not isinstance(residual, float):
            raise TypeError("residual must be of type float")
        if residual <= 0 or residual >= 1:
            raise ValueError("residual must be between 0 and 1")
        self.__residual = residual

    @property
    def period(self):
        return
    
    @property
    def name(self):
        return self.__end_effector
    
    @period.setter
    def period(self, period: float):
        if not isinstance(period, float):
            raise TypeError("period must be of type float")
        if period <= 0:
            raise ValueError("period must be greater than zero")
        self.__period = period
    
    def reset(self, initial_state : typing.Union[Pose, Transform]):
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
        self.__p_real = copy.deepcopy(self.__p)
        self.__q_real = copy.deepcopy(self.__q)        
    
    def __config(self, config, level):
        self.period = config["period"]
        self.residual = config["residual"]
        self.__config_step()
        return config
    
    def __config_step(self):
        self.__step = -numpy.log(self.__residual) / self.__period * self.__time_step
        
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
    
    @property
    def pose_stamped(self) -> PoseStamped:
        p = PoseStamped()
        p.header.frame_id = self.__fixed_frame
        p.pose = self.pose
        return p
    
    @property
    def transform_stamped(self) -> TransformStamped:
        t = TransformStamped()
        t.header.frame_id = self.__fixed_frame
        t.transform = self.transform
        t.child_frame_id = self.__end_effector
        return t
    
    def spin_once(self, transform: Transform = None):

        if transform is not None:
            self.__p_real = numpy.array([transform.translation.x, transform.translation.y, transform.translation.z])
            self.__q_real = numpy.array([transform.rotation.w, transform.rotation.x, transform.rotation.y, transform.rotation.z])
        else:
            self.__p_real = self.__p
            self.__q_real = self.__q

        self.__lock.acquire()
        self.__p = self.__p_real + (self.__p_des - self.__p_real) * self.__step
        self.__q = ts.quaternion_slerp(self.__q_real, self.__q_des, self.__step)
        self.__lock.release()