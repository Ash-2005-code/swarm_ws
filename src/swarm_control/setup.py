from setuptools import setup
import os
from glob import glob

package_name = 'swarm_control'

# Helper function to get all subdirectories for models (KEPT FROM YOUR CODE)
def get_model_files():
    data_files = []
    # Check if 'models' folder exists to avoid errors during build
    if os.path.exists('models'):
        model_path = 'models'
        for root, dirs, files in os.walk(model_path):
            install_dir = os.path.join('share', package_name, root)
            file_list = [os.path.join(root, f) for f in files]
            data_files.append((install_dir, file_list))
    return data_files

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
    ] + get_model_files(), # Dynamically includes all model subfolders
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ash',
    maintainer_email='ash@todo.todo',
    description='Triangle Swarm Control',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # We are moving executables to 'scripts=' below to avoid path issues
        ],
    },
    # --- CRITICAL SECTION ---
    # This registers BOTH your controller and your tracker
    scripts=[
        'scripts/swarm_astar.py', 
        'scripts/aruco_tracker.py'
    ],
)
