
from setuptools import find_packages, setup

package_name = 'my_package'

setup(
    name=package_name,
    version='0.0.1',

    packages=find_packages(),

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
    ],

    install_requires=['setuptools'],

    zip_safe=True,

    maintainer='robot',
    maintainer_email='developer@nextind.eu',

    description='My custom ROS2 node',
    license='Apache-2.0',

    entry_points={
        'console_scripts': [
            'my_node = my_package.main:main',
        ],
    },
)
