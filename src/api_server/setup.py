from setuptools import setup

package_name = "api_server"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=[
        "setuptools", "fastapi", "uvicorn", "pydantic",
    ],
    zip_safe=True,
    maintainer="dev",
    maintainer_email="dev@example.com",
    description="REST API server + ROS2 bridge",
    license="Proprietary",
    entry_points={
        "console_scripts": [
            "api_server = api_server.node:main",
        ],
    },
)
