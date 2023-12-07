# 6-DoF Navigation

Pose filtering package, starting from interactive markers or standard ROS topics. Specifiy output rate and desired converging behaviour.

## Linear interpolation

Fixed the utput update `time_step` $\Delta{t}$, we want to ensure `residual` $\beta$ at `period` $T$, according to the error formula: 

$$ x_{t+1} = x_{t} + (x_{des} - x_t)\alpha \implies \dot{e} = \frac{\Delta{x}}{\Delta{t}} = e_t\frac{\alpha}{\Delta{t}} \implies e(t) = e_0 \exp{\left(-\frac{\alpha}{\Delta{t}}t\right)} $$

Then:

$$ \beta = \exp{\left(-\frac{\alpha}{\Delta{t}}T\right)} \implies \alpha = -\frac{\ln\left({\beta}\right)}{T}\Delta{t} $$


