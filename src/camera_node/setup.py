from setuptools import setup

package_name = "camera_node"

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
    description="camera_node",
    license="Proprietary",
    entry_points={
        "console_scripts": [
            "camera_node = camera_node.node:main",
        ],
    },
)
