from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'prob_rob_labs'

launch_files = glob('launch/*_launch.py') + \
    glob('launch/*_launch.xml') + \
    glob('launch/*.yaml') + \
    glob('launch/*.yml')

data_files=[
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
    (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    (os.path.join('share', package_name, 'launch'), launch_files),
]

# Keep each rosbag's metadata beside its MCAP in the installed package.
for folder, _, files in os.walk('src/final_project/reference_ros_bag'):
    destination = os.path.relpath(folder, 'src/final_project')
    recordings = [os.path.join(folder, f) for f in files
                  if f.endswith('.mcap') or f in ('metadata.yaml', 'recordings.csv')]
    if recordings:
        data_files.append((os.path.join('share', package_name, destination), recordings))

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(where='src', exclude=['test']),
    package_dir={'': 'src'},
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ilija Hadzic',
    maintainer_email='ih2435@columbia.edu',
    description='Prob Rob Labs',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'final_project = final_project.automated_eval:main',
            'automated_eval = final_project.automated_eval:main',
            'door_controller = door_controller.door_controller:main',
            'feature_stats = lab3_bayes.feature_stats:main',
            'lab3_controller = lab3_bayes.controller:main',
            'ekf_odom = lab4_odom.ekf_odom:main',
            'ekf_error = lab4_odom.ekf_error:main',
            'gz_twist_publisher = gz_twist_publisher.gz_twist_publisher:main',
            'image_mean_feature_x = image_mean_feature_x.image_mean_feature_x:main',
            'flaky_door_opener = flaky_door_opener.flaky_door_opener:main',
            'gz_pose_publisher = gz_pose_publisher.gz_pose_publisher:main',
            'cmd_vel_noise_injector = cmd_vel_noise_injector.cmd_vel_noise_injector:main',
            'landmark_distance_bearing = lab5_vision.landmark_distance_bearing:main',
            'landmark_measurement_error = lab5_vision.landmark_measurement_error:main',
            'ekf_localization = lab6_ekf_filter.ekf_localization:main',
            'ekf_pose_error = lab6_ekf_filter.ekf_pose_error:main',
            'map_odom_tf = lab6_ekf_filter.map_odom_tf:main',
        ],
    }
)