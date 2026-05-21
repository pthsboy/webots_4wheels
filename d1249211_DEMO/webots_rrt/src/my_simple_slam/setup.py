import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'my_simple_slam'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        
        # 這裡加上了 + glob('worlds/*.jpg') 來打包地板材質
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.wbt') + glob('worlds/*.jpg')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'resource'), glob('resource/*.urdf')),
        
        # --- 這是新增的！告訴編譯器打包機器人的 PROTO 藍圖 ---
        (os.path.join('share', package_name, 'protos'), glob('protos/*.proto')),
        (os.path.join('share', package_name, 'protos/create_textures'), glob('protos/create_textures/*.jpg')),
        (os.path.join('share', package_name, 'protos/Realsense_meshes'), glob('protos/Realsense_meshes/*.dae')),
        (os.path.join('share', package_name, 'textures/SofaLeather'), glob('textures/SofaLeather/*')),
        (os.path.join('share', package_name, 'textures/WoodFloor'), glob('textures/WoodFloor/*')),
        # 👇 新增這行：打包 config 資料夾裡的所有 YAML 檔 👇
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.xml')),    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'patrol = my_simple_slam.patrol_commander:main',
        ],
    },
)
