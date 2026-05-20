from pathlib import Path

from setuptools import find_packages, setup


setup(
    name="pico_quest_pose",
    version="1.0.0",
    packages=find_packages(include=["oculus_reader", "oculus_reader.*"]),
    license="Apache-2.0 License",
    long_description=Path("README.md").read_text(encoding="utf-8"),
    install_requires=["numpy", "pure-python-adb", "pyyaml"],
    package_data={"": ["APK/teleop-debug.apk"]},
    include_package_data=True,
)
