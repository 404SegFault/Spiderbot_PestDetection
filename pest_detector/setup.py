from distutils.core import setup

from catkin_pkg.python_setup import generate_distutils_setup

setup(**generate_distutils_setup(
    packages=["pest_detector", "pest_detector.vision", "pest_detector.signs", "pest_detector.nodes"],
    package_dir={"": "src"}))
