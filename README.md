# 6-DoF Navigation

Pose filtering package, starting from interactive markers or standard ROS topics. Specifiy output rate and desired converging behaviour.

## Linear interpolation

Fixed output rate the inverse of `time_step` $\Delta{t}$, `residual` $\beta$ at `period` $T$ is ensured by the error formula: 

$$ x_{t+1} = x_{t} + (x_{des} - x_t)\alpha \implies \dot{e} = \frac{\Delta{x}}{\Delta{t}} = -e_t\frac{\alpha}{\Delta{t}} \implies e(t) = e_0 \exp{\left(-\frac{\alpha}{\Delta{t}}t\right)} $$

Then:

$$ \beta = \exp{\left(-\frac{\alpha}{\Delta{t}}T\right)} \implies \alpha = -\frac{\ln\left({\beta}\right)}{T}\Delta{t} $$

<p align="center">
  <img src="./resources/linear_interp.png" width="400" title="hover text">
</p>

The same error formula applies when `alpha` is referred to fraction of quaternion SLERP.
