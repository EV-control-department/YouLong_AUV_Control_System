from setuptools import find_packages, setup

package_name = 'uv_dvl_mitigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'numpy', 'opencv-python'],
    zip_safe=True,
    maintainer='YouLong AUV',
    maintainer_email='youlong@example.com',
    description='Controlled ablation framework for DVL dropout and low-altitude false-lock mitigation.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ablation_runner = uv_dvl_mitigation.ablation_runner:main',
            'fusion_nav = uv_dvl_mitigation.fusion_nav_node:main',
        ],
    },
)
