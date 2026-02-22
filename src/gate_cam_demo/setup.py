from setuptools import setup

package_name = 'gate_cam_demo'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (
            'share/' + package_name + '/launch',
            [
                'launch/gate_cam_debug.launch.py',
                'launch/camera_color_real_test.launch.py',
            ],
        ),
        ('share/' + package_name + '/config', ['config/oak_rgb_color_test.yaml']),
        ('share/' + package_name + '/resource', ['resource/' + package_name]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='Camera gate demo package',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'camera_gate_node = gate_cam_demo.camera_gate_node:main',
            'camera_color_test_node = gate_cam_demo.camera_color_test_node:main',
            'publish_test_gate_image = gate_cam_demo.publish_test_gate_image:main',
            'pi_measure_sim = gate_cam_demo.pi_measure_sim:main',
            'pi_lidar_node = gate_cam_demo.pi_lidar_node:main',
        ],
    },
)
