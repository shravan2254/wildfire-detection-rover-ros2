from setuptools import setup
import os
from glob import glob

package_name = 'our_bot_description'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*')),
        (os.path.join('share', package_name, 'models', 'fire_billboard'), glob('models/fire_billboard/model.*')),
        (os.path.join('share', package_name, 'models', 'fire_billboard', 'materials', 'scripts'), glob('models/fire_billboard/materials/scripts/*')),
        (os.path.join('share', package_name, 'models', 'fire_billboard', 'materials', 'textures'), glob('models/fire_billboard/materials/textures/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='author',
    maintainer_email='todo@todo.com',
    description='The ' + package_name + ' package',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fire_detector = our_bot_description.fire_detector:main',
            'ir_camera_node = our_bot_description.ir_camera_node:main',
            'fire_map_node = our_bot_description.fire_map_node:main',
        ],
    },
)
