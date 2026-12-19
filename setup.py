from pathlib import Path

from setuptools import find_packages, setup

package_name = "kr810_gui"

data_files = [
    ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
    ("share/" + package_name, ["package.xml"]),
    ("share/" + package_name + "/launch", ["launch/kr810_gui.launch.py"]),
]

# Package source-owned portable visualization assets when present. Running
# directly from the source tree reads models/kr810 in place; runtime fallback
# generation uses the user cache instead of modifying an installed package.
for file in Path("models").rglob("*"):
    if file.is_file():
        dest = "share/" + package_name + "/" + str(file.parent).replace("\\", "/")
        data_files.append((dest, [str(file)]))

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(),
    package_data={"kr810_gui": ["native/*.cpp", "ui/assets/*.svg"]},
    data_files=data_files,
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="KR810 project team",
    maintainer_email="kha@localhost",
    description="PySide6 ROS 2 operator GUI for Kassow KR810",
    license="MIT",
    entry_points={
        "console_scripts": [
            "kr810_gui = kr810_gui.main:main",
            "kr810_peripheral_sim = kr810_gui.simulation.cli:main",
            "kr810_offline = kr810_gui.offline.__main__:main",
        ],
    },
)
