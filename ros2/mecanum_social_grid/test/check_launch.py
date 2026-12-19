"""Exercise the installed navigation launch without starting ROS or any node."""

import runpy
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import yaml
from ament_index_python.packages import get_package_share_directory
from dynamuhsim_control.social import add_social_critic
from launch import LaunchContext

NAV = Path(get_package_share_directory("dynamuhsim_navigation"))
LAUNCH = runpy.run_path(str(NAV / "launch/navigation.launch.py"))
YAML = NAV / "config/nav2_mecanum.yaml"


def runtime(**options):
    context = LaunchContext()
    context.launch_configurations.update(
        nav2_params_file=str(YAML),
        odom_source="wheel_ekf",
        use_depth_costmap="false",
        **options,
    )
    tmp = tempfile.TemporaryDirectory()
    with tmp, patch.object(tempfile, "TemporaryDirectory", return_value=tmp):
        actions = LAUNCH["_nav2_bringup_setup"](context)
        return len(actions), yaml.safe_load((Path(tmp.name) / "nav2.yaml").read_text())


class LaunchTests(unittest.TestCase):
    def test_modes_preserve_controller_and_safety(self):
        for supervisor in ["true", "false"]:
            opts = {"use_traversability_safety": supervisor}
            count, baseline = runtime(**opts)
            self.assertEqual(runtime(social_mode="off", **opts), (count, baseline))
            self.assertEqual(
                runtime(social_mode="shadow", **opts), (count + 1, baseline)
            )
            active, cfg = runtime(social_mode="mppi", social_weight="3", **opts)
            self.assertEqual(active, count + 1)
            controller = cfg["controller_server"]["ros__parameters"]["FollowPath"]
            self.assertEqual(controller["critics"].pop(), "SocialGridCritic")
            self.assertEqual(
                controller.pop("SocialGridCritic"),
                {
                    "enabled": True,
                    "topic": "/social/grid",
                    "max_age": 0.25,
                    "cost_weight": 3.0,
                },
            )
            self.assertEqual(cfg, baseline)

    def test_reject_incompatible_configs(self):
        cfg = yaml.safe_load(YAML.read_text())
        for weight in ["nan", "inf", -1]:
            with self.assertRaises(ValueError):
                add_social_critic(cfg, weight)
        add_social_critic(cfg, 0)
        with self.assertRaises(ValueError):
            add_social_critic(cfg, 6.0)
        cfg = yaml.safe_load(YAML.read_text())
        cfg["local_costmap"]["local_costmap"]["ros__parameters"]["global_frame"] = "map"
        with self.assertRaises(ValueError):
            add_social_critic(cfg, 6.0)
        cfg = yaml.safe_load(YAML.read_text())
        cfg["controller_server"]["ros__parameters"]["FollowPath"]["critics"] = [
            "GoalCritic"
        ]
        with self.assertRaises(ValueError):
            add_social_critic(cfg, 6.0)


if __name__ == "__main__":
    unittest.main()
