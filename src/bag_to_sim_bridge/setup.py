from distutils.core import setup
from catkin_pkg.python_setup import generate_distutils_setup

d = generate_distutils_setup(packages=['bag_to_sim_bridge'], package_dir={'': 'src'})

setup(**d)