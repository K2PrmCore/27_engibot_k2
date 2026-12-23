from setuptools import find_packages
from setuptools import setup

setup(
    name='input_interface',
    version='0.0.0',
    packages=find_packages(
        include=('input_interface', 'input_interface.*')),
)
