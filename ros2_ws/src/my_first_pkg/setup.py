from setuptools import find_packages, setup

package_name = 'my_first_pkg'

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
            'FK_node = my_first_pkg.Fk_node:main',
            'Ik_node = my_first_pkg.Ik_node:main',
            'control_cinematico = my_first_pkg.control_cinematico:main',
            'sim_servo_node = my_first_pkg.sim_servo_node:main',
            'camara_node = my_first_pkg.camara_node:main',
        ],
    },
)
