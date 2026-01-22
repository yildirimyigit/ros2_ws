from setuptools import find_packages, setup

package_name = 'fr3_cartesian_commander'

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
    zip_safe=True,
    maintainer='hargalaten',
    maintainer_email='matteo.dallevedove@unitn.it',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pose_plan_execute = fr3_cartesian_commander.pose_plan_execute:main',
        ],
    },
)
