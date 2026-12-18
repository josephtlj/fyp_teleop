from glob import glob

from setuptools import setup

package_name = "fyp_monitor"

setup(
    name=package_name,
    version="0.1.0",
    packages=[],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/urdf", glob("urdf/*.urdf")),
        ("share/" + package_name + "/meshes", glob("meshes/*.stl")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Joseph",
    maintainer_email="167979343+josephtlj@users.noreply.github.com",
    description="Live monitoring of the FYP system through foxglove_bridge.",
    license="MIT",
)
