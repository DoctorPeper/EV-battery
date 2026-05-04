from setuptools import setup

package_name = "logger_node"

setup(
    name=package_name,
    version="2.3.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="cellctrl",
    maintainer_email="cellctrl@example.com",
    description="Cycle log persistence (SQLite) — Phase 2.3",
    license="MIT",
    entry_points={
        "console_scripts": [
            "logger_node = logger_node.node:main",
        ],
    },
)
