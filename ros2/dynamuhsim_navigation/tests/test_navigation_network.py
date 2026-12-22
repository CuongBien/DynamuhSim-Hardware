"""Regression tests for Jetson Nav2 discovery. No robot nodes or hardware."""
from pathlib import Path
import runpy
from unittest.mock import patch
import xml.etree.ElementTree as ET

import pytest

pytest.importorskip("launch")
pytest.importorskip("launch_ros")
from launch import LaunchContext

NAV = Path(__file__).resolve().parents[1]
module = runpy.run_path(str(NAV / "launch/navigation.launch.py"))
network = module["_navigation_network"]


def configured(env):
    context = LaunchContext()
    # LaunchContext.environment is process-wide. Never mutate the test runner.
    with patch.dict(context.environment, env, clear=True):
        for action in network(context):
            action.execute(context)
        return dict(context.environment)


@pytest.mark.parametrize("initial", [
    {},
    {"ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET"},
    {"ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"},
])
def test_local_profile(initial):
    env = configured(dict(initial, ROS_DOMAIN_ID="87"))
    assert env["ROS_DOMAIN_ID"] == "87"
    assert env["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "SYSTEM_DEFAULT"
    root = ET.parse(env["FASTRTPS_DEFAULT_PROFILES_FILE"])
    ns = {"": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}
    assert root.findtext(".//useBuiltinTransports", namespaces=ns) == "false"
    assert root.findtext(".//interfaceWhiteList/address", namespaces=ns) == "127.0.0.1"
    assert root.findtext(".//initialPeersList/locator/udpv4/address", namespaces=ns) == "127.0.0.1"
    assert int(root.findtext(".//maxInitialPeersRange", namespaces=ns)) >= 40


@pytest.mark.parametrize("override", [
    {"DYNAMUHSIM_DDS_MODE": "inherit", "ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET"},
    {"ROS_AUTOMATIC_DISCOVERY_RANGE": "OFF"},
    {"ROS_STATIC_PEERS": "10.0.0.1"},
    {"ROS_DISCOVERY_SERVER": "127.0.0.1:11811"},
    {"RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp"},
    {"FASTRTPS_DEFAULT_PROFILES_FILE": "custom.xml"},
    {"FASTDDS_DEFAULT_PROFILES_FILE": "custom.xml"},
    {"ROS_LOCALHOST_ONLY": "1"},
])
def test_preserve_explicit_environment(override):
    assert configured(override) == override
