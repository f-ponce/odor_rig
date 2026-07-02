from setuptools import find_packages, setup

package_name = 'odor_rig'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
    ('share/ament_index/resource_index/packages',
        ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    ('share/' + package_name + '/launch', ['launch/odor_rig.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='fponce',
    maintainer_email='fponce@fas.harvard.edu',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'tunnel_detector_node = odor_rig.tunnel_detector_node:main',
            'fly_tracker_node     = odor_rig.fly_tracker_node:main',
            'image_saver_node     = odor_rig.image_saver_node:main',
            'alicat_node          = odor_rig.alicat_node:main',
            'ni6501_node          = odor_rig.ni6501_node:main',
            'exp_seq_node = odor_rig.exp_seq_node:main',
        ],
    },
)
