# Quest

```bash
adb shell pm clear com.oculus.vrshell
python oculus_reader/reader.py --rate 50
```

# PICO

The `.deb` below installs the system XRoboToolkit PC Service only. It does not
install the Python `xrobotoolkit_sdk` module.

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

If your current Python environment is already Python 3.10 with `numpy` and ROS1
available where needed, install only the Python SDK:

```bash
python -m pip install "numpy==1.26.4" cmake pybind11 setuptools
export CMAKE_PREFIX_PATH="$(python -m pybind11 --cmakedir)"
python -m pip install --no-build-isolation -e external_dependencies/XRoboToolkit-PC-Service-Pybind_X86_and_ARM64/
```

If your Python environment does not match, create the lightweight venv:

```bash
bash install_scripts/install_pico.sh
source .venv_teleop/bin/activate
```

For ROS1/RViz visualization, source your system ROS environment first:

```bash
source /opt/ros/noetic/setup.bash
```

If the service script is not installed at `/opt/apps/roboticsservice/runService.sh`:

```bash
export XROBOTOOLKIT_SERVICE_SCRIPT=/path/to/runService.sh
```

```bash
python gear_sonic/scripts/pico_raw_pose_reader.py --auto-start-service --service-script auto --ros-viz --ros-open-rviz
```
