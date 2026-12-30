from setuptools import find_packages, setup

package_name = 'symbiote_teleop'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},  # makes colcon test run them
    zip_safe=True,
    maintainer='vivyn-kilari',
    maintainer_email='197048501+VivynKilari@users.noreply.github.com',
    description='Controller window for driving the Builder Robot',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': ['controller = symbiote_teleop.controller:main'],
    },
)
