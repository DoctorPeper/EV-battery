from setuptools import setup

package_name = "system_schemas"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools", "pydantic>=2.5.0"],
    zip_safe=True,
    maintainer="dev",
    maintainer_email="dev@example.com",
    description="Common JSON schemas (Pydantic) for cell control",
    license="Proprietary",
    entry_points={"console_scripts": []},
)
