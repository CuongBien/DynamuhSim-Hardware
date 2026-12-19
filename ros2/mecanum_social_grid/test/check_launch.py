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


class DrivetrainConsistencyTests(unittest.TestCase):
    def test_mppi_model_matches_smoother(self):
        # Omni with a zero smoother Y axis stalls: MPPI plans strafing that never runs.
        for opts in [{}, {"social_mode": "mppi"}]:
            _, cfg = runtime(**opts)
            mppi = cfg["controller_server"]["ros__parameters"]["FollowPath"]
            smoother = cfg["velocity_smoother"]["ros__parameters"]
            lateral = [smoother[k][1] for k in ("max_velocity", "min_velocity", "max_accel", "max_decel")]
            self.assertEqual(mppi["motion_model"], "DiffDrive")
            self.assertEqual(mppi["vy_max"], 0.0)
            self.assertEqual(lateral, [0.0, 0.0, 0.0, 0.0])


if __name__ == "__main__":
    unittest.main()
