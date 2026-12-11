from setuptools import find_packages, setup

package_name = "labter"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="labter",
    maintainer_email="tastestar91@gmail.com",
    description="랩퍼 로봇 제어 (Doosan M0609 + RG2)",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "key_move = labter.key_move:main",
            "slot_move = labter.slot_move:main",
            "lid_open = labter.lid_open:main",
        ],
    },
)
