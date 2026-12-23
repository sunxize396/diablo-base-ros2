"""ROS-independent reference PD/VMC core. No timer, publisher, or device I/O.

Equations follow L-SY's ROS1 controller, including derivative-on-error. This
core is for offline review until calibration and actuator supervision exist.
"""
import math

KP = (15.0,18.0,0.3,15.0,18.0,0.3)
KD = (0.3,0.2,0.0,0.3,0.2,0.0)
SIGNS = (-1.0,-1.0,1.0,-1.0,-1.0,1.0)


def vector6(values):
    if len(values)!=6 or not all(math.isfinite(v) for v in values):
        raise ValueError("six finite values required")
    return list(values)


def leg_geometry(phi1,phi2,l1=0.14,l2=0.14):
    if not all(math.isfinite(v) for v in (phi1,phi2,l1,l2)) or l1<=0 or l2<=0:
        raise ValueError("invalid geometry")
    x=l1*math.cos(phi1)+l2*math.cos(phi1+phi2)
    y=l1*math.sin(phi1)+l2*math.sin(phi1+phi2)
    radius=math.hypot(x,y)
    if radius<1e-6:
        raise ValueError("singular near-zero leg radius")
    dx=(-l1*math.sin(phi1)-l2*math.sin(phi1+phi2),-l2*math.sin(phi1+phi2))
    dy=(l1*math.cos(phi1)+l2*math.cos(phi1+phi2),l2*math.cos(phi1+phi2))
    jacobian=([(dx[i]*x+dy[i]*y)/radius for i in range(2)],
              [(dy[i]*x-dx[i]*y)/(radius*radius) for i in range(2)])
    return radius, math.atan2(y,x)-math.pi/2, jacobian


def vmc_effort(phi1,phi2,radial_force,angular_effort=0.0):
    if not math.isfinite(radial_force) or not math.isfinite(angular_effort):
        raise ValueError("invalid virtual effort")
    _,_,jacobian=leg_geometry(phi1,phi2)
    return [jacobian[0][i]*radial_force+jacobian[1][i]*angular_effort for i in range(2)]


class ReferenceController:
    def __init__(self, *, torque_limits, max_command_age, max_feedback_age,
                 gravity_force=60.0, add_gravity=True, action_inertia=0.0,
                 leg_d_mode="error_difference"):
        self.limits=vector6(torque_limits)
        if any(not 0<v<=50 for v in self.limits):
            raise ValueError("explicit limits must be within protocol range (0,50]; this is not a hardware safety rating")
        if not all(math.isfinite(v) and v>0 for v in (max_command_age,max_feedback_age)):
            raise ValueError("explicit positive age limits required")
        if not math.isfinite(gravity_force) or not math.isfinite(action_inertia) or not 0<=action_inertia<=1:
            raise ValueError("invalid controller configuration")
        if leg_d_mode not in ("error_difference","measured_velocity"):
            raise ValueError("unknown leg D mode")
        self.max_command_age=max_command_age
        self.max_feedback_age=max_feedback_age
        self.gravity_force=gravity_force
        self.add_gravity=add_gravity
        self.inertia=action_inertia
        self.leg_d_mode=leg_d_mode
        self.reset()

    def reset(self):
        self.last_errors=[0.0]*6
        self.last_targets=[0.0]*6

    def step(self, targets, positions, velocities, dt, *, command_age, feedback_age):
        targets,positions,velocities=map(vector6,(targets,positions,velocities))
        if not math.isfinite(dt) or dt<=0:
            raise ValueError("positive finite dt required")
        if not all(math.isfinite(v) and v>=0 for v in (command_age,feedback_age)):
            raise ValueError("nonnegative finite ages required")
        if command_age>self.max_command_age or feedback_age>self.max_feedback_age:
            # No invented 'zero torque is safe' fallback: actuator supervisor must
            # implement and test a firmware-specific stop/mode transition.
            raise TimeoutError("stale command or feedback; no torque result produced")
        errors=[0.0]*6
        raw=[0.0]*6
        for i in range(6):
            if i in (2,5):
                errors[i]=targets[i]-velocities[i]
            else:
                reference=(1-self.inertia)*targets[i]+self.inertia*self.last_targets[i]
                errors[i]=reference-positions[i]
            derivative=(errors[i]-self.last_errors[i])/dt
            if i not in (2,5) and self.leg_d_mode=="measured_velocity":
                derivative=-velocities[i]
            raw[i]=KP[i]*errors[i]+KD[i]*derivative
        feedforward=[0.0]*6
        if self.add_gravity:
            for hip,knee in ((0,1),(3,4)):
                # Same hip_bias/knee_bias and serial linkage as source controller.
                phi1=math.pi+positions[hip]-0.13433
                phi2=positions[knee]-math.pi+0.2687
                effort=vmc_effort(phi1,phi2,self.gravity_force)
                feedforward[hip],feedforward[knee]=effort
                raw[hip]+=effort[0]
                raw[knee]+=effort[1]
        if not all(math.isfinite(v) for v in raw):
            raise ValueError("nonfinite controller output")
        limited=[max(-limit,min(limit,v)) for v,limit in zip(raw,self.limits)]
        self.last_errors=errors
        self.last_targets=targets
        return {"raw_joint_torques":raw,"gravity_feedforward":feedforward,
                "limited_joint_torques":limited,
                "wire_motor_torques":[v*s for v,s in zip(limited,SIGNS)],
                "clipped_indices":[i for i,(a,b) in enumerate(zip(raw,limited)) if a!=b],
                "leg_derivative_mode":self.leg_d_mode,"transmitted":False}
