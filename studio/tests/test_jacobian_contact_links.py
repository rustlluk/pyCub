"""Check Jacobians against simulator motion at the Exercise 4 contact links."""
import os
import queue
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from icub_pybullet.pycub import pyCub, set_visualizer_factory
from studio.sim_bridge import EmbeddedVisualizerProxy


class ContactJacobianTests(unittest.TestCase):
    def test_linear_columns_match_link_motion(self):
        root = Path(__file__).resolve().parents[2]
        with tempfile.TemporaryDirectory() as work, patch.dict(os.environ, {"PYCUB_CACHE_DIR": work}):
            config = Path(work) / "world.yaml"
            config.write_text(
                f"parent: {root}/exercises/exercise_4/configs/exercise_4_3.yaml\n"
                "skin:\n  num_cores: 1\ndebug: false\n"
            )
            set_visualizer_factory(lambda client: EmbeddedVisualizerProxy(client, queue.Queue()))
            try:
                sim = pyCub(config=str(config))
                try:
                    for chain, end in (("left_leg", "l_lower_leg"), ("right_arm", "r_forearm"),
                                       ("left_arm", "l_forearm")):
                        jacobian, joints = sim.compute_jacobian(chain, end=end)
                        start = sim.chains[chain][0]

                        def relative_position():
                            base = sim.getLinkState(sim.robot, sim.precomputed_link_ids[start],
                                                    computeForwardKinematics=True)
                            tip = sim.getLinkState(sim.robot, sim.precomputed_link_ids[end],
                                                   computeForwardKinematics=True)
                            inverse = sim.invertTransform(base[4], base[5])
                            return np.asarray(sim.multiplyTransforms(*inverse, tip[4], tip[5])[0])

                        initial = relative_position()
                        self.assertEqual(jacobian.shape, (6, len(joints)))
                        for column, name in enumerate(joints):
                            with self.subTest(chain=chain, joint=name):
                                joint_id, _ = sim.find_joint_id(name)
                                angle = sim.getJointState(sim.robot, joint_id)[0]
                                sim.resetJointState(sim.robot, joint_id, angle + 0.001)
                                measured = (relative_position() - initial) / 0.001
                                sim.resetJointState(sim.robot, joint_id, angle)
                                np.testing.assert_allclose(jacobian[:3, column], measured, atol=0.001)
                finally:
                    sim.disconnect()
            finally:
                set_visualizer_factory(None)
