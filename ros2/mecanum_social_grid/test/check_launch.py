"""Exercise the installed navigation launch without starting ROS or any node."""

import runpy
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import yaml
from ament_index_python.packages import get_package_share_directory
from dynamuhsim_control.mecanum import apply_strafe_policy
from dynamuhsim_control.social import add_social_critic
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription

NAV = Path(get_package_share_directory("dynamuhsim_navigation"))
LAUNCH = runpy.run_path(str(NAV / "launch/navigation.launch.py"))
YAML = NAV / "config/nav2_mecanum.yaml"


def runtime(**options):
    context = LaunchContext()
    context.launch_configurations.update(
        nav2_params_file=str(YAML),
        odom_source="wheel_ekf",
        use_depth_costmap="false",
    )
    context.launch_configurations.update(options)
    tmp = tempfile.TemporaryDirectory()
    with tmp, patch.object(tempfile, "TemporaryDirectory", return_value=tmp):
        actions = LAUNCH["_nav2_bringup_setup"](context)
        return len(actions), yaml.safe_load((Path(tmp.name) / "nav2.yaml").read_text())


class LaunchTests(unittest.TestCase):
    def test_camera_default_and_external_driver(self):
        description = LAUNCH["generate_launch_description"]()
        for mode, override, expected in [
            ("off", None, "false"),
            ("shadow", None, "true"),
            ("mppi", None, "true"),
            ("shadow", "false", "false"),
            ("off", "true", "true"),
        ]:
            context = LaunchContext()
            context.launch_configurations["social_mode"] = mode
            if override is not None:
                context.launch_configurations["use_camera"] = override
            for action in description.entities:
                if isinstance(action, DeclareLaunchArgument):
                    action.execute(context)
            self.assertEqual(context.launch_configurations["use_camera"], expected)

    def test_modes_preserve_controller_and_safety(self):
        for opts in [
            {},
            {"use_depth_costmap": "true"},
            {"use_traversability_costmap": "true"},
            {"use_traversability_safety": "true"},
            {"odom_source": "lidar"},
        ]:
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

    def test_social_includes_rgbd_tutr(self):
        for opts, detector in [({}, "true"), ({"social_detector": "false"}, "false")]:
            context = LaunchContext()
            context.launch_configurations.update(
                nav2_params_file=str(YAML),
                odom_source="wheel_ekf",
                use_depth_costmap="false",
                social_mode="shadow",
                **opts,
            )
            tmp = tempfile.TemporaryDirectory()
            with tmp, patch.object(tempfile, "TemporaryDirectory", return_value=tmp):
                actions = LAUNCH["_nav2_bringup_setup"](context)
            (include,) = [
                e
                for e in actions[1].get_sub_entities()
                if isinstance(e, IncludeLaunchDescription)
            ]
            source = include.launch_description_source
            source.get_launch_description(context)
            self.assertTrue(source.location.endswith("/launch/social_rgbd.launch.py"))
            args = dict(include.launch_arguments)
            self.assertEqual(args["start_detector"], detector)
            self.assertEqual(args["social_mode"], "shadow")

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


class MecanumStrafeTests(unittest.TestCase):
    def lateral(self, cfg):
        smoother = cfg["velocity_smoother"]["ros__parameters"]
        mppi = cfg["controller_server"]["ros__parameters"]["FollowPath"]
        keys = ("max_velocity", "min_velocity", "max_accel", "max_decel")
        return [smoother[k][1] for k in keys], mppi["vy_max"]

    def test_yaml_matches_mppi(self):
        cfg = yaml.safe_load(YAML.read_text())
        before = self.lateral(cfg)
        self.assertEqual(before, ([0.2, -0.2, 1.5, -1.5], 0.2))
        apply_strafe_policy(cfg, True)
        self.assertEqual(self.lateral(cfg), before)

    def test_launch_strafe_switch(self):
        for opts, expected in [
            ({}, ([0.2, -0.2, 1.5, -1.5], 0.2)),
            ({"allow_strafe": "true"}, ([0.2, -0.2, 1.5, -1.5], 0.2)),
            ({"allow_strafe": "false"}, ([0.0, 0.0, 0.0, 0.0], 0.0)),
            ({"allow_strafe": "false", "social_mode": "mppi"}, ([0.0, 0.0, 0.0, 0.0], 0.0)),
        ]:
            _, cfg = runtime(**opts)
            self.assertEqual(self.lateral(cfg), expected)
            smoother = cfg["velocity_smoother"]["ros__parameters"]
            # X and theta limits are untouched.
            self.assertEqual(smoother["max_velocity"][::2], [0.28, 1.0])
            self.assertEqual(smoother["max_decel"][::2], [-1.5, -2.0])

    def test_reject_inconsistent(self):
        cfg = yaml.safe_load(YAML.read_text())
        cfg["controller_server"]["ros__parameters"]["FollowPath"]["motion_model"] = "DiffDrive"
        with self.assertRaises(ValueError):
            apply_strafe_policy(cfg, True)
        cfg = yaml.safe_load(YAML.read_text())
        cfg["controller_server"]["ros__parameters"]["FollowPath"]["vy_max"] = 0.0
        with self.assertRaises(ValueError):
            apply_strafe_policy(cfg, True)


if __name__ == "__main__":
    unittest.main()
