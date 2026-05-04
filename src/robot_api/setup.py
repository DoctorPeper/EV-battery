from setuptools import setup

package_name = "robot_api"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="dev",
    maintainer_email="dev@example.com",
    description="robot_api",
    license="Proprietary",
    entry_points={
        "console_scripts": [
            "robot_api = robot_api.node:main",
        ],
    },
)
