from setuptools import setup
package_name = 'sbc_plus_frontend'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kyoko Iwashita',
    maintainer_email='ee223103@meiji.ac.jp',
    description='Frontend: keyframe/BEV',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'frontend_node = sbc_plus_frontend.frontend_node:main',
        ]},
)