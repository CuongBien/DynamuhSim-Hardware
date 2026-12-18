from glob import glob

from setuptools import find_packages, setup

package_name = "dynamuhsim_social"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="wina_robot",
    maintainer_email="wina_robot@dynamuhsim.local",
    description="Human tracking, CVM prediction and costmap human filters for the DynamuhSim social MPPI critics.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "human_tracker = dynamuhsim_social.human_tracker:main",
            "leg_pose_tracker = dynamuhsim_social.leg_pose_tracker:main",
            "cvm_predictor = dynamuhsim_social.cvm_predictor:main",
            "human_scan_filter = dynamuhsim_social.human_scan_filter:main",
            "human_cloud_filter = dynamuhsim_social.human_cloud_filter:main",
        ],
    },
)
