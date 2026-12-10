from setuptools import setup

package_name = "m0609_color"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="hbeom",
    description="Isaac Sim 손목 카메라 색 감지 (파랑 1, 초록 2)",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "m0609_color_detector = m0609_color.m0609_color_detector:main",
        ],
    },
)
