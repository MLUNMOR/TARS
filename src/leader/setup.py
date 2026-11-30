from setuptools import find_packages, setup

package_name = 'leader'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    install_requires=['setuptools', 'rclpy', 'geometry_msgs'],
    zip_safe=True,
    maintainer='marc',
    maintainer_email='mlunmor@etsinf.upv.es',
    description='TODO: Package description',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'teleop_keyboard = leader.teleop_keyboard:main',
        ],
    },
)