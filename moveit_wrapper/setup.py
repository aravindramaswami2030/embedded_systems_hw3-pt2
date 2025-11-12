"""Setup file for moveit_wrapper package."""

from pathlib import Path

from setuptools import find_packages, setup


def recursive_files(prefix, path):
    """
    Recurse over path returning a list suitable for setuptools data_files.

    :param prefix: prefix path to prepend to the path
    :param path: Path to directory to recurse. No trailing '/'
    :return: List of tuples. First element of each tuple is destination path,
    second element is a list of files to copy to that path
    """
    return [
        (
            str(Path(prefix) / subdir),
            [str(file) for file in subdir.glob('*') if not file.is_dir()],
        )
        for subdir in Path(path).glob('**')
    ]


package_name = 'moveit_wrapper'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
       ('share/ament_index/resource_index/packages',
        ['resource/' + package_name]),
       ('share/' + package_name, ['package.xml']),
       *recursive_files('share/' + package_name, 'launch'),
       *recursive_files('share/' + package_name, 'config')
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='saifahmadgit',
    maintainer_email='saif.ahmad98745@gmail.com',
    description='franka robot moveit wrapper for pick and place',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'pick_node = moveit_wrapper.pick:main',
            'test_node = moveit_wrapper.test:main'
        ],
    },
)
