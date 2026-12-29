"""Exercise the installed navigation launch without starting ROS or any node."""

import runpy
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import yaml
from ament_index_python.packages import get_package_share_directory
from dynamuhsim_control.social import add_social_critic
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.utilities import evaluate_parameters

NAV = Path(get_package_share_directory("dynamuhsim_navigation"))
LAUNCH = runpy.run_path(str(NAV / "launch/navigation.launch.py"))
YAML = NAV / "config/nav2_mecanum.yaml"


def runtime(**options):
    context = LaunchContext()
    context.launch_configurations.update(
        nav2_params_file=str(YAML),
        odom_source="wheel_ekf",
        use_depth_costmap="false",
        allow_strafe="true",
    )
    context.launch_configurations.update(options)
    tmp = tempfile.TemporaryDirectory()
    with tmp, patch.object(tempfile, "TemporaryDirectory", return_value=tmp):
        actions = LAUNCH["_nav2_bringup_setup"](context)
        return len(actions), yaml.safe_load((Path(tmp.name) / "nav2.yaml").read_text())


class LaunchTests(unittest.TestCase):
    def test_gpu_default_and_explicit_cpu_reference(self):
        with patch.dict(os.environ):
            os.environ.pop("DYNAMUHSIM_SOCIAL_BACKEND", None)
            default = self.drive_context()
            explicit = self.drive_context(social_backend="cpu")
        self.assertEqual(default["social_backend"], "tensorrt")
        self.assertEqual(explicit["social_backend"], "cpu")
        self.assertEqual(default["social_profile"], "gst")
        self.assertEqual(self.drive_context(social_profile="eth")["social_profile"], "eth")
        for mode in ("shadow", "mppi"):
            for profile in ("eth", "full52"):
                self.assertEqual(runtime(social_mode=mode), runtime(social_mode=mode, social_profile=profile))

    def drive_context(self, **options):
        context = LaunchContext()
        context.launch_configurations.update(options)
        for action in LAUNCH["generate_launch_description"]().entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        LAUNCH["_validate_drive_mode"](context)
        return context.launch_configurations

    def test_predictive_requires_mppi_and_preserves_safety(self):
        default = self.drive_context()
        self.assertEqual([default[k] for k in ("social_mode", "social_planning", "social_source", "social_weight")],
                         ["mppi", "predictive", "fused", "8.0"])
        for options in ({"social_mode": "off"}, {"social_mode": "shadow"}, {"social_profile": "eth"}):
            self.assertEqual(self.drive_context(**options)["social_planning"], "grid")
        for mode, profile in (("off", "gst"), ("shadow", "gst"), ("shadow", "dual"), ("shadow", "full52"), ("mppi", "eth")):
            with self.assertRaisesRegex(ValueError, "predictive requires"):
                runtime(social_mode=mode, social_profile=profile, social_planning="predictive")
        for strafe in ("true", "false"):
            opts = dict(social_mode="mppi", allow_strafe=strafe, use_traversability_safety="true")
            _, base = runtime(**opts)
            _, v3 = runtime(**opts, social_planning="predictive")
            key = lambda cfg: cfg["controller_server"]["ros__parameters"]["FollowPath"]
            extra = key(v3).pop("SocialGridCritic")
            old = key(base).pop("SocialGridCritic")
            self.assertTrue(extra["predictive"])
            self.assertEqual(extra["cruise_speed"], key(v3)["vx_max"])
            self.assertEqual(extra["lateral_speed"], 0.25 if strafe == "true" else 0.0)
            self.assertEqual(old, {k: extra[k] for k in old})
            self.assertEqual(v3, base)

    def test_planner_settings_belong_to_the_profile(self):
        from dynamuhsim_control.social import GST, NEAR_FAR

        options = dict(social_mode="mppi", social_planning="predictive")
        critic = lambda **more: runtime(**options, **more)[1]["controller_server"]["ros__parameters"]["FollowPath"]["SocialGridCritic"]
        plain = critic(social_profile="dual")
        self.assertFalse(set(plain) & (set(NEAR_FAR) | set(GST)))  # V4 keeps the defaults of the critic
        self.assertEqual(critic(social_profile="near_far"), plain | NEAR_FAR)
        self.assertEqual(critic(social_profile="gst"), plain | GST)
        self.assertEqual(critic(), plain | GST)

    def test_forecast_ablation_switches_reach_the_node(self):
        from dynamuhsim_control.social_launch import forecaster_actions

        names = ("social_fused_ids", "social_warm_start", "social_warm_start_std")
        self.assertEqual([self.drive_context()[k] for k in names], ["true", "true", "0.35"])
        share = Path(get_package_share_directory("mecanum_social_grid"))
        describe = runpy.run_path(str(share / "launch/social_depth.launch.py"))["generate_launch_description"]
        for values, typed in ((("true", "true", "0.35"), (True, True, 0.35)),
                              (("false", "true", "0.35"), (False, True, 0.35)),
                              (("true", "false", "0.5"), (True, False, 0.5))):
            context = LaunchContext()
            context.launch_configurations.update(self.drive_context(**dict(zip(names, values))))
            group, = forecaster_actions(context)
            include = next(a for a in group.get_sub_entities() if hasattr(a, "launch_arguments"))
            passed = {k: v if isinstance(v, str) else v.perform(context) for k, v in include.launch_arguments}
            self.assertEqual(tuple(passed[k] for k in names), values)
            context.launch_configurations.update(passed)
            node = next(a for a in describe().entities if getattr(a, "node_executable", None) == "social_stgcnn")
            params = evaluate_parameters(context, node._Node__parameters)[0]
            self.assertEqual(tuple(params[k] for k in names), typed)

    def test_profiles_that_may_drive_v3_match_the_models(self):
        import sys
        from dynamuhsim_control import social_launch

        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
        from stgcnn_core import PROFILES

        self.assertEqual(social_launch.PROFILES, {name: p.predictive for name, p in PROFILES.items()})
        for profile in ("dual", "near_far", "cv8", "tutr", "imm", "full52_robust", "tutr_robust"):
            self.assertEqual(self.drive_context(social_profile=profile)["social_planning"], "predictive")
            runtime(social_mode="mppi", social_profile=profile, social_planning="predictive")
        self.assertEqual(self.drive_context(social_profile="eth")["social_planning"], "grid")

    def test_imm_config_reaches_the_node_and_needs_real_measurements(self):
        from dynamuhsim_control.social_launch import forecaster_actions

        def context(**options):
            result = LaunchContext()
            result.launch_configurations.update(self.drive_context(**options))
            return result

        self.assertEqual(self.drive_context()["social_imm_config"], "")
        drive = context(social_profile="imm", social_imm_config="/data/mine.yaml")
        group, = forecaster_actions(drive)
        include = next(a for a in group.get_sub_entities() if hasattr(a, "launch_arguments"))
        drive.launch_configurations.update({k: v if isinstance(v, str) else v.perform(drive) for k, v in include.launch_arguments})
        share = Path(get_package_share_directory("mecanum_social_grid"))
        for launch, executable in (("social_depth", "social_stgcnn"), ("social_demo", "social_demo")):
            describe = runpy.run_path(str(share / f"launch/{launch}.launch.py"))["generate_launch_description"]
            for action in describe().entities:
                if isinstance(action, DeclareLaunchArgument):
                    action.execute(drive)
            node = next(a for a in describe().entities if getattr(a, "node_executable", None) == executable)
            params = evaluate_parameters(drive, node._Node__parameters)[0]
            self.assertEqual((params["social_profile"], params["social_imm_config"]), ("imm", "/data/mine.yaml"))
        with self.assertRaisesRegex(ValueError, "social_fused_ids"):
            forecaster_actions(context(social_profile="imm", social_fused_ids="false"))

    def test_model_veto_switch_reaches_the_critic(self):
        self.assertEqual(self.drive_context()["social_model_veto"], "true")
        for value in ("true", "false"):
            _, cfg = runtime(social_mode="mppi", social_planning="predictive", social_model_veto=value)
            critic = cfg["controller_server"]["ros__parameters"]["FollowPath"]["SocialGridCritic"]
            self.assertIs(critic["model_veto"], value == "true")

    def test_diagnostic_uses_the_critic_age_limit(self):
        script = Path(__file__).resolve().parents[1] / "scripts/social_check.py"
        limit = runpy.run_path(str(script))["CRITIC_AGE_MS"]
        _, cfg = runtime(social_mode="mppi")
        critic = cfg["controller_server"]["ros__parameters"]["FollowPath"]["SocialGridCritic"]
        self.assertEqual(limit, 1000 * critic["max_age"])

    def test_alignment_only_when_required(self):
        self.assertEqual(self.drive_context()["social_source"], "fused")
        for mode in ("off", "shadow", "mppi"):
            for source in ("depth", "yolo_rgbd", "fused"):
                for vo in ("true", "false"):
                    context = LaunchContext()
                    context.launch_configurations.update(social_mode=mode, social_source=source)
                    align = LAUNCH["_align_camera_depth"](vo).perform(context)
                    expected = vo == "true" or (mode != "off" and source != "depth")
                    self.assertEqual(align, str(expected).lower())

    def test_detector_launch_selection(self):
        share = Path(get_package_share_directory("mecanum_social_grid"))
        launch = runpy.run_path(str(share / "launch/social_depth.launch.py"))
        context = LaunchContext()
        context.launch_configurations.update(social_source="depth", social_start_yolo="true",
                                             yolo_engine_path="/missing.engine")
        self.assertEqual(launch["detector"](context), [])
        context.launch_configurations.update(social_source="yolo_rgbd", social_start_yolo="false")
        # CPU setup deliberately omits the Jetson-only perception package.
        with patch.dict(launch["detector"].__globals__, {"get_package_share_directory": lambda _: str(share)}):
            self.assertEqual(launch["detector"](context), [])
            context.launch_configurations.update(social_start_yolo="true")
            with self.assertRaises(FileNotFoundError):
                launch["detector"](context)
            with tempfile.NamedTemporaryFile() as engine:
                context.launch_configurations.update(yolo_engine_path=engine.name)
                self.assertEqual(len(launch["detector"](context)), 1)

    def test_drive_selection_and_legacy_flag(self):
        for options, expected in [
            ({}, ("mecanum", "true")),
            ({"drive_mode": "mecanum"}, ("mecanum", "true")),
            ({"drive_mode": "diff_drive"}, ("diff_drive", "false")),
            ({"allow_strafe": "false"}, ("diff_drive", "false")),
        ]:
            config = self.drive_context(**options)
            self.assertEqual((config["drive_mode"], config["allow_strafe"]), expected)
            for social_mode in ("off", "shadow", "mppi"):
                _, cfg = runtime(allow_strafe=config["allow_strafe"], social_mode=social_mode)
                controller = cfg["controller_server"]["ros__parameters"]["FollowPath"]
                self.assertEqual(controller["motion_model"], "Omni" if expected[1] == "true" else "DiffDrive")
                self.assertEqual("SocialGridCritic" in controller["critics"], social_mode == "mppi")
                if expected[1] == "false":
                    self.assertEqual(controller["vy_max"], 0.0)
                    self.assertEqual(controller["vy_std"], 0.0)
                    for key in ("max_velocity", "min_velocity", "max_accel", "max_decel"):
                        self.assertEqual(cfg["velocity_smoother"]["ros__parameters"][key][1], 0.0)
        for mode, strafe in (("diff_drive", "true"), ("mecanum", "false")):
            with self.assertRaisesRegex(ValueError, "conflicts"):
                self.drive_context(drive_mode=mode, allow_strafe=strafe)

    def test_every_profile_uses_hybrid_drive_and_backs_off_when_stuck(self):
        supervised = {"use_traversability_costmap": "true", "use_traversability_safety": "true"}
        for options, strafes in (
            ({}, True), ({"allow_strafe": "false"}, False),
            (supervised, True), ({**supervised, "allow_strafe": "false"}, False),
        ):
            _, cfg = runtime(**options)
            controller = cfg["controller_server"]["ros__parameters"]["FollowPath"]
            self.assertTrue(controller["PathAngleCritic"]["enabled"])
            self.assertEqual(controller["vy_max"] > 0.0, strafes)
            self.assertLess(cfg["velocity_smoother"]["ros__parameters"]["min_velocity"][0], 0.0)
            tree = Path(cfg["bt_navigator"]["ros__parameters"]["default_nav_to_pose_bt_xml"])
            self.assertEqual(tree.name, "navigate_with_backoff.xml")
            self.assertTrue(tree.is_file())

    def test_every_drive_launch_defaults_to_mecanum_and_accepts_diff_drive(self):
        def arguments(launch, **options):
            context = LaunchContext()
            context.launch_configurations.update(options)
            for action in launch["generate_launch_description"]().entities:
                if isinstance(action, DeclareLaunchArgument):
                    action.execute(context)
            return context

        for name in ("navigation", "slam", "first_navigation", "rviz_navigation", "costmap_check"):
            launch = runpy.run_path(str(NAV / f"launch/{name}.launch.py"))
            self.assertEqual(arguments(launch).launch_configurations["drive_mode"], "mecanum", name)
            for mode, strafe in (("mecanum", "true"), ("diff_drive", "false")):
                config = arguments(launch, drive_mode=mode).launch_configurations
                self.assertEqual(config["drive_mode"], mode, name)
                self.assertEqual(config.get("allow_strafe", strafe), strafe, name)

    def test_file_based_launches_apply_the_selected_drive_to_every_node(self):
        for name, setup, options in (
            ("first_navigation", "launch_nodes", {"drive_profile": "pwm45"}),
            ("first_navigation", "launch_nodes", {"drive_profile": "limited"}),
            ("rviz_navigation", "_nav_nodes_setup", {}),
        ):
            launch = runpy.run_path(str(NAV / f"launch/{name}.launch.py"))
            for mode in ("mecanum", "diff_drive"):
                context = LaunchContext()
                context.launch_configurations.update(drive_mode=mode, **options)
                for action in launch["generate_launch_description"]().entities:
                    if isinstance(action, DeclareLaunchArgument):
                        action.execute(context)
                nodes = {}
                with patch.dict(launch[setup].__globals__, {"Node": lambda **kw: nodes.update({kw["name"]: kw})}):
                    launch[setup](context)

                def value(node, key):
                    found = None
                    for source in nodes[node]["parameters"]:
                        params = source if isinstance(source, dict) else (
                            yaml.safe_load(Path(source).read_text()).get(node, {}).get("ros__parameters", {}))
                        if key in params:
                            found = params[key]
                            continue
                        for part in key.split("."):
                            params = params.get(part) if isinstance(params, dict) else None
                        found = params if params is not None else found
                    return found
                strafes = mode == "mecanum"
                label = f"{name} {options} {mode}"
                vy = value("controller_server", "FollowPath.vy_max")
                self.assertEqual(value("controller_server", "FollowPath.motion_model"),
                                 "Omni" if strafes else "DiffDrive", label)
                self.assertEqual(vy > 0.0, strafes, label)
                self.assertTrue(value("controller_server", "FollowPath.PathAngleCritic.enabled"), label)
                self.assertEqual(value("velocity_smoother", "max_velocity")[1], vy, label)
                self.assertEqual(value("velocity_smoother", "min_velocity")[1], -vy, label)
                self.assertEqual(value("velocity_smoother", "max_velocity")[0],
                                 value("controller_server", "FollowPath.vx_max"), label)
                self.assertIs(value("cmd_vel_bridge", "allow_strafe"), strafes, label)
                # Every launch that drives has the same AI cost and the same way out when stuck.
                self.assertIn("SocialGridCritic", value("controller_server", "FollowPath.critics"), label)
                self.assertIn("CostCritic", value("controller_server", "FollowPath.critics"), label)
                self.assertEqual(value("controller_server", "FollowPath.SocialGridCritic.cost_weight"), 8.0, label)
                self.assertIs(value("controller_server", "FollowPath.SocialGridCritic.predictive"), True, label)
                self.assertEqual(value("controller_server", "FollowPath.SocialGridCritic.lateral_speed"), vy, label)
                self.assertEqual(value("controller_server", "FollowPath.SocialGridCritic.cruise_speed"),
                                 value("controller_server", "FollowPath.vx_max"), label)
                self.assertLess(value("velocity_smoother", "min_velocity")[0], 0.0, label)
                self.assertEqual(value("controller_server", "progress_checker.movement_time_allowance"), 8.0, label)
                tree = Path(value("bt_navigator", "default_nav_to_pose_bt_xml"))
                self.assertEqual(tree.name, "navigate_with_backoff.xml", label)
                manager = next(n for k, n in nodes.items() if k.startswith("lifecycle_manager"))
                managed = manager["parameters"][0]["node_names"]
                self.assertTrue({"behavior_server", "collision_monitor"} <= set(managed), label)
                self.assertTrue(set(managed) <= set(nodes), label)
                self.assertIs(value("cmd_vel_bridge", "enable_output"), True, label)
                self.assertIn("dry_run", value("cmd_vel_bridge", "out_topic").perform(context), label)
                context.launch_configurations.update(social_mode="off", social_planning="grid", use_camera="false")
                with patch.dict(launch[setup].__globals__, {"Node": lambda **kw: nodes.update({kw["name"]: kw})}):
                    launch[setup](context)
                self.assertNotIn("SocialGridCritic", value("controller_server", "FollowPath.critics"), label)
                if strafes:
                    self.assertGreaterEqual(value("cmd_vel_bridge", "max_vy"), vy, label)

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

    def test_rooms_are_optional_and_do_not_change_nav2(self):
        self.assertEqual(self.drive_context()["rooms_file"], "auto")
        for mode in ("off", "shadow", "mppi"):
            self.assertEqual(
                runtime(social_mode=mode, rviz="true"),
                runtime(social_mode=mode, rviz="true", rooms_file="auto"),
            )
        with tempfile.TemporaryDirectory() as directory:
            context = LaunchContext()
            context.launch_configurations.update(
                self.drive_context(map=str(Path(directory) / "e2.yaml"))
            )
            self.assertEqual(len(LAUNCH["_semantic_rooms_setup"](context)), 1)  # info only
            Path(directory, "e2_rooms.yaml").write_text(
                "map: e2.yaml\nrooms: {E2.104: {x: 1, y: 2, yaw: 0}}\n"
            )
            self.assertEqual(len(LAUNCH["_semantic_rooms_setup"](context)), 2)
            context.launch_configurations["rooms_file"] = "none"
            self.assertEqual(LAUNCH["_semantic_rooms_setup"](context), [])

    def test_modes_preserve_controller_and_safety(self):
        for opts in [
            {},
            {"allow_strafe": "false"},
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
                    "max_age": 0.60,
                    "cost_weight": 3.0,
                },
            )
            self.assertEqual(cfg, baseline)

    def test_social_mppi_coexists_with_depth_and_strict_supervisor_chain(self):
        _, cfg = runtime(social_mode="mppi", use_depth_costmap="true",
                         use_traversability_costmap="true", use_traversability_safety="true")
        local = cfg["local_costmap"]["local_costmap"]["ros__parameters"]
        self.assertIn("voxel_layer", local["plugins"])
        self.assertIn("traversability_layer", local["plugins"])
        self.assertTrue(local["track_unknown_space"])
        monitor = cfg["collision_monitor"]["ros__parameters"]
        self.assertEqual(monitor["observation_sources"], ["scan", "depth_points"])
        self.assertTrue(monitor["enable_stamped_cmd_vel"])
        self.assertEqual(monitor["cmd_vel_in_topic"], "/traversability/velocity_limit")
        self.assertEqual(monitor["cmd_vel_out_topic"], "/traversability/collision_checked")
        self.assertIn("SocialGridCritic", cfg["controller_server"]["ros__parameters"]["FollowPath"]["critics"])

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

    def test_flat_floor_demo_limits_both_drive_modes_and_keeps_sensor_chain(self):
        _, baseline = runtime(allow_strafe="false")
        diff_iterations = baseline["controller_server"]["ros__parameters"]["FollowPath"]["iteration_count"]
        for strafe, limits, reverse, iterations in (
            ("false", [.16, 0., .65], -0.10, diff_iterations),
            ("true", [.22, .15, .75], -0.12, 1),
        ):
            _, cfg = runtime(flat_floor_demo="true", allow_strafe=strafe,
                             use_traversability_costmap="true", use_traversability_safety="true")
            controller = cfg["controller_server"]["ros__parameters"]["FollowPath"]
            smoother = cfg["velocity_smoother"]["ros__parameters"]
            monitor = cfg["collision_monitor"]["ros__parameters"]
            self.assertEqual(smoother["max_velocity"], limits)
            self.assertEqual(smoother["min_velocity"], [reverse, -limits[1], -limits[2]])
            self.assertEqual(controller["vx_max"], limits[0])
            self.assertEqual(controller["vx_min"], reverse)
            self.assertEqual(controller["vy_max"], limits[1])
            self.assertEqual(controller["iteration_count"], iterations)
            self.assertEqual(controller["batch_size"], 400)
            self.assertEqual(controller["time_steps"], 35)
            self.assertEqual(controller["PathAngleCritic"]["mode"], 0)
            self.assertEqual(controller["PreferForwardCritic"]["cost_weight"], 8.0)
            self.assertEqual(monitor["observation_sources"], ["scan", "depth_points"])
            self.assertTrue(monitor["enable_stamped_cmd_vel"])
        with self.assertRaisesRegex(ValueError, "requires the local CommandOwner"):
            runtime(flat_floor_demo="true")


if __name__ == "__main__":
    unittest.main()
