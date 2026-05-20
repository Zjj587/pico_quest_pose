# pico_quest_pose

Quest + PICO pose-reading bundle.

This repository copies the Quest stack from `oculus_reader` and the PICO stack from
`GR00T-WholeBodyControl` into one tree. The original source repos were left untouched.

This bundle avoids Git LFS for broken upstream pointer-only assets. PICO PC
Service `.deb` packages should be downloaded from the official XR-Robotics
release page when needed.

## Quest

```bash
adb shell pm clear com.oculus.vrshell
python oculus_reader/reader.py --rate 50
```

This reads Quest head/controller poses, publishes ROS1 visualization, and saves TUM
trajectories by default.

## PICO

### Environment

The PICO reader needs two layers:

- System service: official XRoboToolkit PC Service `.deb`
- Python module: `xrobotoolkit_sdk` installed in the Python environment that runs `pico_raw_pose_reader.py`

The `.deb` command below installs the system service only. It does not install
the Python `xrobotoolkit_sdk` module.

Recommended known-good Python side:

- Python 3.10
- `numpy==1.26.4`
- `cmake`, `pybind11`, `setuptools` for building `xrobotoolkit_sdk`
- ROS1 Noetic or compatible ROS1 Python packages if using `--ros-viz`
  (`rospy`, `geometry_msgs`, `nav_msgs`, `tf2_ros`, `rviz`)

Install the official XRoboToolkit PC Service first:

```bash
# Ubuntu 22.04 x86_64
wget https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases/download/v1.0.0/XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb
sudo apt install ./XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb

# Ubuntu 24.04 x86_64
wget https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases/download/v1.0.0/XRoboToolkit_PC_Service_1.0.0_ubuntu_24.04_amd64.deb
sudo apt install ./XRoboToolkit_PC_Service_1.0.0_ubuntu_24.04_amd64.deb

# ARM64
wget https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases/download/v1.0.0/XRoboToolkit-PC-Service_1.0.0.0_arm64.deb
sudo apt install ./XRoboToolkit-PC-Service_1.0.0.0_arm64.deb
```

If your current Python environment already matches the Python requirements,
install only the Python SDK into that environment:

```bash
python -m pip install "numpy==1.26.4" cmake pybind11 setuptools
export CMAKE_PREFIX_PATH="$(python -m pybind11 --cmakedir)"
python -m pip install --no-build-isolation -e external_dependencies/XRoboToolkit-PC-Service-Pybind_X86_and_ARM64/
```

If your current Python environment does not match, create the lightweight venv:

```bash
bash install_scripts/install_pico.sh
source .venv_teleop/bin/activate
```

`install_scripts/install_pico.sh` creates `.venv_teleop` with Python 3.10 and
only installs `numpy` plus `xrobotoolkit_sdk`. It does not install
`gear_sonic[teleop]`, MuJoCo simulation dependencies, or Unitree SDK packages.

If the service script is not installed at `/opt/apps/roboticsservice/runService.sh`,
set it explicitly:

```bash
export XROBOTOOLKIT_SERVICE_SCRIPT=/path/to/runService.sh
```

For ROS1/RViz visualization, source your ROS environment before running:

```bash
source /opt/ros/noetic/setup.bash
```

Then run:

```bash
python gear_sonic/scripts/pico_raw_pose_reader.py --auto-start-service --service-script auto --ros-viz --ros-open-rviz
```

This reads Pico headset/controller poses and publishes ROS1 pose/path/TF topics.

## Layout

- `oculus_reader/`: Quest reader and APK
- `gear_sonic/`: PICO reader and visualizer
- `decoupled_wbc/`: Pico SDK client wrapper and local launch binaries
- `external_dependencies/`: bundled SDK/runtime dependencies
- `app_source/`: Quest APK source
