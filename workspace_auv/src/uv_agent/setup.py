from glob import glob
from setuptools import setup

package_name = 'uv_agent'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/agent_launch.py']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config/skills', glob('config/skills/*.json')),
        ('share/' + package_name + '/config/missions', glob('config/missions/*.txt')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='origin',
    maintainer_email='origin@example.com',
    description='YouLong AUV camera-LLM agent (MVP)',
    license='GPL-3.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'agent = uv_agent.agent_node:main',
            'skill_server = uv_agent.skill_server:main',
            'agent_supervisor = uv_agent.supervisor:main',
        ],
    },
)
