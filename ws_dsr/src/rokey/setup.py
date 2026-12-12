from setuptools import find_packages, setup
import glob, os

package_name = 'rokey'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob.glob(os.path.join('launch', '*.launch.py'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='BL',
    maintainer_email='mail@mail.com',
    description='TODO: Package description',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'simple_move = rokey.move:main',
            'simple_input = rokey.simple_input:main',
            'moveit_demo = rokey.moveit_py_demo:main',
            'grip_test = rokey.grip_test:main',
            'pour_move = rokey.pour_move:main',
            'lid_close = rokey.lid_close:main',
            'shake_move = rokey.shake_move:main',
            'full_process = rokey.full_process:main',
            'full_process2 = rokey.full_process2:main',
            'pour_move2 = rokey.pour_move2:main',
            'pour_unit = rokey.pour_unit:main',
        ],
    },
)
