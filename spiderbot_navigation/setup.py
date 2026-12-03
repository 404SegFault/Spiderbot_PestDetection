from distutils.core import setup

from catkin_pkg.python_setup import generate_distutils_setup

setup(**generate_distutils_setup(
    packages=["spiderbot_navigation", "spiderbot_navigation.planning", "spiderbot_navigation.inspection"],
    package_dir={"": "src"}))
