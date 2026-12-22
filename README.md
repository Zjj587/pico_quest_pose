# pico_quest_pose

Record **Meta Quest or PICO headset and controller motion** as three TUM
trajectories. Watch the head and each hand move in ROS1/RViz, then inspect the
files offline. The headset supplies the tracking; this is a Python recorder,
not a robot controller.

| Hardware | Start here | Default files |
| --- | --- | --- |
| Meta Quest | [USB and ADB](#quest) | `trajectories/<session>_{hmd,left,right}.tum` |
| PICO | [Install the service and SDK](#environment), then [connect over Wi-Fi](#pico) | `tum_trajectories_<session>/{head,left,right}.tum` |

**First recording:** Move just the left controller, then the right, then the
headset. Stop with Ctrl+C and [check the three tracks](#check-a-recording).
No robot is needed for this test.

[Quest reader](oculus_reader/reader.py) | [Quest data example](data_format.md) | [PICO reader](gear_sonic/scripts/pico_raw_pose_reader.py)

## Environment

For PICO, start with these two dependencies:

- System service: official XRoboToolkit PC Service `.deb`
- Python module: `xrobotoolkit_sdk` installed in the Python environment that runs `pico_raw_pose_reader.py`

The `.deb` command below installs the system service only. It does not install
the Python `xrobotoolkit_sdk` module.

Recommended known-good Python side:

- Python 3.10
- numpy==1.26.4
- cmake, pybind11, setuptools for building `xrobotoolkit_sdk`
- ROS1 Noetic or compatible ROS1 Python packages for the default PICO reader
  (`rospy`, `geometry_msgs`, `nav_msgs`, `tf2_ros`, `rviz`)

Install **one** XRoboToolkit PC Service build for your system:

**Ubuntu 22.04 x86_64**

```bash
wget https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases/download/v1.0.0/XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb
sudo apt install ./XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb
```

**Ubuntu 24.04 x86_64**

```bash
wget https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases/download/v1.0.0/XRoboToolkit_PC_Service_1.0.0_ubuntu_24.04_amd64.deb
sudo apt install ./XRoboToolkit_PC_Service_1.0.0_ubuntu_24.04_amd64.deb
```

**ARM64**

```bash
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

### Alternative: virtual environment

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

## Quest

Connect the headset with a USB 3.0 or faster data cable, authorize USB
debugging and check that `adb devices` lists it as `device`. The reader imports
NumPy and `ppadb`. For the live view, source your ROS1 environment first.

```bash
python oculus_reader/reader.py --rate 50
```

To record without ROS visualization, add `--no-ros-viz`. The reader saves
trajectories on exit. A controller can have fewer samples than the headset if
its pose is missing.

## PICO

After [setup](#environment), connect the PICO and the computer to the same
Wi-Fi network. In XRoboToolkit on the headset, select the computer, choose
**Send**, and run the following from the repository root with ROS1 sourced:

```bash
python gear_sonic/scripts/pico_raw_pose_reader.py --auto-start-service --service-script auto --ros-viz --ros-open-rviz
```

This publishes ROS1 pose, path and TF topics.

Wait for `Live Pico data stream detected.` before moving the devices. If you
see `NO_DATA`, check the PC service and the selected computer on the headset.

## Check a recording

Check that each file contains pose rows. An empty file is not a recording.
After a recording, run the matching check from the directory where you
started the reader. Each command counts rows across matching sessions.

```bash
# Quest
wc -l trajectories/*.tum
```

```bash
# PICO
wc -l tum_trajectories_*/*.tum
```

Compare the newest session with the motion you made. Both writers timestamp
rows on the host. A requested loop rate is not a measured tracking frequency,
and these files alone do not establish hardware synchronization or accuracy.

## Layout

- `oculus_reader/`: Quest reader and APK
- `gear_sonic/`: PICO reader and visualizer
- `decoupled_wbc/`: Pico SDK client wrapper and local launch binaries
- `external_dependencies/`: bundled SDK/runtime dependencies
- `app_source/`: Quest APK source
