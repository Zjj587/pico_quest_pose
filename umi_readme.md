# Quest

```bash
adb shell pm clear com.oculus.vrshell
python oculus_reader/reader.py --rate 50
```

# PICO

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

```bash
bash install_scripts/install_pico.sh
source .venv_teleop/bin/activate
python gear_sonic/scripts/pico_raw_pose_reader.py --auto-start-service --service-script auto --ros-viz --ros-open-rviz
```

`install_scripts/install_pico.sh` creates `.venv_teleop` with Python 3.10 and
only installs `numpy` plus `xrobotoolkit_sdk`. It does not install
`gear_sonic[teleop]`, simulation dependencies, or Unitree SDK packages.

For ROS1/RViz visualization, source your system ROS environment first:

```bash
source /opt/ros/noetic/setup.bash
```

If the service script is not installed at `/opt/apps/roboticsservice/runService.sh`:

```bash
export XROBOTOOLKIT_SERVICE_SCRIPT=/path/to/runService.sh
```
