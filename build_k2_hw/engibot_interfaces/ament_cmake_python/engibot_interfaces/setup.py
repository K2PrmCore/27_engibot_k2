from setuptools import find_packages
from setuptools import setup

setup(
    name='engibot_interfaces',
    version='0.0.0',
    packages=find_packages(
        include=('engibot_interfaces', 'engibot_interfaces.*')),
)
