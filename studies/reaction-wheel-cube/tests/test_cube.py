import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from control import (BRAKE_POWER, EDGE_AXIS, MAX_SPEED, MOTOR_POWER, Setup, allocation)
from experiment import falling_cube, summarize, transfer
from model import Cube


class CubeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cube=Cube()
        cls.output=transfer(cls.cube,Setup())

    def test_face_edge_corner_transfer_has_unilateral_contact(self):
        report=summarize(self.cube,self.output)
        self.assertEqual(set(self.output["mode"]),{"face","edge","vertex"})
        self.assertGreater(report["minimum_normal_load_n"],.8)
        self.assertGreater(report["minimum_friction_margin_n"],.6)
        self.assertGreater(report["minimum_vertex_gap_m"],-1e-8)
        self.assertLess(report["final_tilt_degrees"],.4)
        self.assertLess(report["peak_rotor_speed_rad_s"],MAX_SPEED)
        self.assertLess(report["peak_motor_power_w"],MOTOR_POWER)
        self.assertLess(report["peak_brake_power_w"],BRAKE_POWER)
        self.assertLess(report["energy_residual_j"],2e-7)
        self.assertLess(report["corner_yaw_momentum_drift_nms"],1e-7)

    def test_independent_integrators_agree(self):
        comparison=transfer(self.cube,Setup(),method="RK45")
        np.testing.assert_allclose(comparison["center"],self.output["center"],atol=2e-6)
        np.testing.assert_allclose(comparison["momentum"],self.output["momentum"],atol=2e-6)
        self.assertLess(abs(comparison["state"][-1,14]-self.output["state"][-1,14]),.005)

    def test_around_edge_net_torque_computes_same_acceleration(self):
        rotation=Rotation.from_rotvec(EDGE_AXIS*.45)
        layout=Cube(tilted=True)
        state=np.r_[rotation.as_quat(),EDGE_AXIS*.32,[.02,-.08,.03],[0,0,0]]
        command=np.array([.05,-.22,.04])
        derivative=layout.dynamics(state,command,layout.edge,EDGE_AXIS)
        total_momentum=layout.momentum(state,layout.edge)
        dynamic_torque=(layout.locked(layout.edge)@derivative[4:7]+layout.axes@derivative[7:10]
                         +np.cross(state[4:7],total_momentum))
        self.assertAlmostEqual(EDGE_AXIS@dynamic_torque,
                               EDGE_AXIS@layout.gravity_torque(rotation,layout.edge),places=12)

    def test_impact_obeys_rotor_momentum_restitution_and_energy(self):
        for mu,e in [(.7,.22),(.12,.22),(.7,0.)]:
            cube=Cube(friction=mu)
            result=falling_cube(cube,e)
            self.assertGreater(result["energy_loss"],0)
            self.assertGreaterEqual(cube.cone_margin(result["impulse"]),-1e-9)
            self.assertGreater(result["vertices"][:,:,2].min(),-1e-8)
            left,right=result["before"],result["after"]
            r=Rotation.from_quat(left[:4])
            vertex=r.apply(result["corner"])
            def velocity(z):
                return z[16:19]+np.cross(r.apply(z[4:7]),vertex)
            self.assertAlmostEqual(velocity(right)[2],-e*velocity(left)[2],places=9)
            self.assertAlmostEqual(np.linalg.norm(right[7:10]-left[7:10]+
                                   np.asarray(cube.wheel_inertia)*cube.axes.T@(right[4:7]-left[4:7])),
                                   0.,places=9)
            np.testing.assert_allclose(cube.mass*(right[16:19]-left[16:19]),result["impulse"],atol=1e-10)
            angular_change=r.apply(cube.momentum(right,None)-cube.momentum(left,None))
            np.testing.assert_allclose(angular_change,np.cross(vertex,result["impulse"]),atol=1e-10)

    def test_allocation_with_tilted_axes_near_saturation(self):
        cube=Cube(tilted=True)
        target=np.array([.59,-.62,.51])
        speed=np.array([320.,-302.,162.])
        def error(method):
            u=allocation(cube,target,speed*np.asarray(cube.wheel_inertia),method,False)
            self.assertLessEqual(max(abs(u*speed)),MOTOR_POWER+1e-8)
            return np.linalg.norm(cube.axes@u-target)
        self.assertLess(error("bounded"),error("component"))
