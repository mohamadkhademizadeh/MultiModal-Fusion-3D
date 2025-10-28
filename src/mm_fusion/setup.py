from setuptools import setup
package_name = 'mm_fusion'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/fusion.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Radar + Camera + LiDAR fusion',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'fusion = mm_fusion.fusion_node:main',
            'sim_multisensor = mm_fusion.sim_pub:main',
        ],
    },
)
