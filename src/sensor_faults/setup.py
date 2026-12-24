from setuptools import setup

package_name = "gnss_denied_faults"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    package_dir={package_name: "."},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Kerem Bilgic",
    maintainer_email="keremblgc76@gmail.com",
    description="Sensor dropout and fault relay node (/odom, /imu, /scan -> /faulted/...) for Group G14.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "fault_injector = gnss_denied_faults.fault_injector_node:main",
        ],
    },
)
