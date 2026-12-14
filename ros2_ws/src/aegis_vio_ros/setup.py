from glob import glob
from setuptools import setup

package = "aegis_vio_ros"
setup(
    name=package, version="0.2.0", packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package]),
        ("share/" + package, ["package.xml"]),
        ("share/" + package + "/launch", glob("launch/*.py")),
        ("share/" + package + "/worlds", glob("worlds/*.sdf")),
        ("share/" + package + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"], zip_safe=True,
    entry_points={"console_scripts": [
        "estimator = aegis_vio_ros.estimator:main",
        "guard = aegis_vio_ros.guard:main",
        "smoke = aegis_vio_ros.smoke:main",
    ]},
)
