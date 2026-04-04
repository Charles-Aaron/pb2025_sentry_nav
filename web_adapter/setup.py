from setuptools import find_packages, setup

package_name = 'web_adapter'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Lihan Chen',
    maintainer_email='lihanchen2004@163.com',
    description='ROS2 web adapter for pb2025 sentry nav integration.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'web_adapter_node = web_adapter.web_adapter_node:main',
        ],
    },
)
