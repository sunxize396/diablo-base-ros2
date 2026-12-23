import math
import unittest
from control_core import ReferenceController,leg_geometry,vmc_effort


class ControlCoreTests(unittest.TestCase):
    def make(self,**kwargs):
        return ReferenceController(torque_limits=[26]*6,max_command_age=.05,max_feedback_age=.03,**kwargs)

    def test_jacobian_against_finite_differences(self):
        for a,b in ((.4,-1.2),(2.9,-2.7),(-.5,.8)):
            _,_,jac=leg_geometry(a,b)
            for i in (0,1):
                delta=1e-6
                plus=leg_geometry(a+(delta if i==0 else 0),b+(delta if i==1 else 0))
                minus=leg_geometry(a-(delta if i==0 else 0),b-(delta if i==1 else 0))
                self.assertAlmostEqual(jac[0][i],(plus[0]-minus[0])/(2*delta),places=7)
                angle=math.atan2(math.sin(plus[1]-minus[1]),math.cos(plus[1]-minus[1]))
                self.assertAlmostEqual(jac[1][i],angle/(2*delta),places=7)

    def test_virtual_work(self):
        _,_,j=leg_geometry(2.8,-2.6)
        dq=(.3,-.2)
        effort=vmc_effort(2.8,-2.6,60,1.5)
        virtual_power=60*sum(a*b for a,b in zip(j[0],dq))+1.5*sum(a*b for a,b in zip(j[1],dq))
        self.assertAlmostEqual(sum(a*b for a,b in zip(effort,dq)),virtual_power,places=12)

    def test_reference_pd_derivative_and_hold(self):
        controller=self.make(add_gravity=False)
        targets=[.1,.2,2,.1,.2,-2]
        first=controller.step(targets,[0]*6,[0]*6,.002,command_age=0,feedback_age=0)
        self.assertAlmostEqual(first['raw_joint_torques'][0],16.5)
        self.assertAlmostEqual(first['raw_joint_torques'][1],23.6)
        second=controller.step(targets,[0]*6,[0]*6,.002,command_age=0,feedback_age=0)
        self.assertAlmostEqual(second['raw_joint_torques'][0],1.5)
        self.assertAlmostEqual(second['raw_joint_torques'][2],.6)

    def test_saturation_and_stale_rejection(self):
        controller=self.make(add_gravity=False)
        result=controller.step([10]*6,[0]*6,[0]*6,.002,command_age=0,feedback_age=0)
        self.assertTrue(result['clipped_indices'])
        self.assertTrue(all(abs(v)<=26 for v in result['wire_motor_torques']))
        self.assertFalse(result['transmitted'])
        with self.assertRaises(TimeoutError):
            controller.step([0]*6,[0]*6,[0]*6,.002,command_age=.1,feedback_age=0)
        with self.assertRaises(ValueError):
            controller.step([],[],[],.002,command_age=0,feedback_age=0)
        with self.assertRaises(ValueError):
            leg_geometry(0,math.pi)

    def test_training_velocity_damping_mode(self):
        controller=self.make(add_gravity=False,leg_d_mode="measured_velocity")
        result=controller.step([.1,.2,0,.1,.2,0],[0]*6,[.1,.2,0,.1,.2,0],.002,command_age=0,feedback_age=0)
        self.assertAlmostEqual(result['raw_joint_torques'][0],1.47)
        self.assertAlmostEqual(result['raw_joint_torques'][1],3.56)


if __name__=='__main__':
    unittest.main()
