from glob import glob
from setuptools import find_packages, setup

setup(name="rone_ros2", version="0.1.0", packages=find_packages(),
      data_files=[("share/ament_index/resource_index/packages", ["resource/rone_ros2"]),
                  ("share/rone_ros2", ["package.xml"]),
                  ("share/rone_ros2/launch", glob("launch/*.launch.py")),
                  ("share/rone_ros2/config", glob("config/*"))],
      install_requires=["setuptools"], zip_safe=True,
      maintainer="R1 Systems", maintainer_email="noreply@github.com",
      url="https://github.com/r1systems/rone-swerve-module/issues",
      description="RONE ROS control and measured wheel odometry", license="MIT",
      tests_require=["pytest"],
      entry_points={"console_scripts": [
          "gateway = rone_ros2.gateway:main", "odometry = rone_ros2.odometry_node:main",
          "feedback_bridge = rone_ros2.feedback_bridge:main"]})
