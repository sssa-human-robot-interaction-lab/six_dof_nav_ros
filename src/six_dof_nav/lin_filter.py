#!/usr/bin/env python

import numpy
from threading import Lock
from typing import List

from dynamic_reconfigure.server import Server
from six_dof_nav.cfg import LinFilterConfig

class LinFilter:

    __lock = Lock()

    def __init__(self, initial_state: List[float], time_step : float = 0.01, residual : float = 0.05, period : float = 0.2):


        if not isinstance(time_step, float):
            raise TypeError("time_step must be of type float")
        if time_step <= 0 or time_step > period:
            raise ValueError("time_step must be greater than zero and reasonabily less than period")
        self.__time_step = time_step       

        self.residual = residual
        self.period = period

        if isinstance(initial_state, tuple) and isinstance(initial_state[0], float):
            initial_state = list(initial_state)
        if not isinstance(initial_state, list):
            raise TypeError("initial_state must be of type list[float]")
        if not isinstance(initial_state[0], float):
            raise TypeError("initial_state must be of type list[float]")
        
        self.__x = numpy.array(initial_state)
        
        self.__x_des = self.__x

        Server(LinFilterConfig, self.__config)

    @property
    def data(self) -> List[float]:
        return self.__x.tolist()
    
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
    
    @period.setter
    def period(self, period: float):
        if not isinstance(period, float):
            raise TypeError("period must be of type float")
        if period <= 0:
            raise ValueError("period must be greater than zero")
        self.__period = period
    
    def __config(self, config, level):
        self.period = config["period"]
        self.residual = config["residual"]
        self.__config_step()
        return config
    
    def __config_step(self):
        self.__step = -numpy.log(self.__residual) / self.__period * self.__time_step
        
    def update(self, state : List[float]):
        
        if isinstance(state, tuple) and isinstance(state[0], float):
            state = list(state)        
        if not isinstance(state, list):
            raise TypeError("new state must be of type list[float]")
        if not isinstance(state[0], float):
            raise TypeError("new state must be of type list[float]")
        
        self.__x_des = state
    
    def spin_once(self):

        self.__lock.acquire()
        self.__x += (self.__x_des - self.__x) * self.__step
        self.__lock.release()