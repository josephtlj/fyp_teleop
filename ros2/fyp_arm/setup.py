from glob import glob

from setuptools import setup

package_name = "fyp_arm"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/console", glob("console/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Joseph",
    maintainer_email="167979343+josephtlj@users.noreply.github.com",
    description="DOFBOT arm driver and Arm Console.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "arm_driver = fyp_arm.arm_driver:main",
            "teleop = fyp_arm.teleop:main",
            "body = fyp_arm.body:main",
        ],
    },
)
