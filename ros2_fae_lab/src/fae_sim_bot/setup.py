from setuptools import setup

package_name = 'fae_sim_bot'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Toby',
    maintainer_email='toby@example.com',
    description='ROS2 Humble FAE communication and fault diagnosis simulation lab',
    license='MIT',
    entry_points={
        'console_scripts': [
            'robot_sim = fae_sim_bot.robot_sim_node:main',
            'customer_ctrl = fae_sim_bot.customer_ctrl_node:main',
            'rogue_pub = fae_sim_bot.rogue_pub_node:main',
        ],
    },
)
