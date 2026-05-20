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

Then run:

```bash
bash install_scripts/install_pico.sh
source .venv_teleop/bin/activate
python gear_sonic/scripts/pico_raw_pose_reader.py --auto-start-service --service-script auto --ros-viz --ros-open-rviz
```

`install_scripts/install_pico.sh` creates `.venv_teleop` with Python 3.10 and
only installs the lightweight Python dependencies needed by the raw pose reader:
`numpy` and `xrobotoolkit_sdk`. It does not install `gear_sonic[teleop]`,
MuJoCo simulation dependencies, or Unitree SDK packages.

ROS1/RViz visualization uses system ROS packages. Source your ROS environment
before running the command above, for example:

```bash
source /opt/ros/noetic/setup.bash
```

If the service script is not installed at `/opt/apps/roboticsservice/runService.sh`,
set it explicitly:

```bash
export XROBOTOOLKIT_SERVICE_SCRIPT=/path/to/runService.sh
```

This reads Pico headset/controller poses and publishes ROS1 pose/path/TF topics.

## Layout

- `oculus_reader/`: Quest reader and APK
- `gear_sonic/`: PICO reader and visualizer
- `decoupled_wbc/`: Pico SDK client wrapper and local launch binaries
- `external_dependencies/`: bundled SDK/runtime dependencies
- `app_source/`: Quest APK source
