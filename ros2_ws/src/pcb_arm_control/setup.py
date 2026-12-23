from setuptools import find_packages, setup

package_name = 'pcb_arm_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sergio Edmundo Beltran Abalos',
    maintainer_email='sergio.beltran@utec.edu.pe',
    description='Kinematics, servo simulation and PCB hole detection for a 4-DOF manipulator',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'fk_node = pcb_arm_control.fk_node:main',
            'ik_node = pcb_arm_control.ik_node:main',
            'control_xyz_node = pcb_arm_control.control_xyz_node:main',
            'sim_servo_node = pcb_arm_control.sim_servo_node:main',
            'hole_detector_node = pcb_arm_control.hole_detector_node:main',
        ],
    },
)
