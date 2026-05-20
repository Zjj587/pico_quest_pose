try:
    from oculus_reader.FPS_counter import FPSCounter
    from oculus_reader.buttons_parser import parse_buttons
except ModuleNotFoundError:
    # Allow running this file directly: python oculus_reader/reader.py
    from FPS_counter import FPSCounter
    from buttons_parser import parse_buttons
import numpy as np
import threading
import time
import os
import shutil
import subprocess
import argparse
import datetime
import signal
import xmlrpc.client
from pathlib import Path
from ppadb.client import Client as AdbClient
import sys

def eprint(*args, **kwargs):
    RED = "\033[1;31m"  
    sys.stderr.write(RED)
    print(*args, file=sys.stderr, **kwargs)
    RESET = "\033[0;0m"
    sys.stderr.write(RESET)


def matrix_to_quaternion(matrix):
    """Convert a 4x4 homogeneous transform matrix to quaternion (x, y, z, w)."""
    m = np.array(matrix, dtype=np.float64)
    trace = m[0, 0] + m[1, 1] + m[2, 2]

    if trace > 0.0:
        s = np.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * s
        qx = (m[2, 1] - m[1, 2]) / s
        qy = (m[0, 2] - m[2, 0]) / s
        qz = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        qw = (m[2, 1] - m[1, 2]) / s
        qx = 0.25 * s
        qy = (m[0, 1] + m[1, 0]) / s
        qz = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        qw = (m[0, 2] - m[2, 0]) / s
        qx = (m[0, 1] + m[1, 0]) / s
        qy = 0.25 * s
        qz = (m[1, 2] + m[2, 1]) / s
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        qw = (m[1, 0] - m[0, 1]) / s
        qx = (m[0, 2] + m[2, 0]) / s
        qy = (m[1, 2] + m[2, 1]) / s
        qz = 0.25 * s

    quat = np.array([qx, qy, qz, qw], dtype=np.float64)
    norm = np.linalg.norm(quat)
    if norm == 0.0:
        return np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
    return quat / norm


def transform_to_tum_row(timestamp, transform):
    translation = transform[:3, 3]
    quat = matrix_to_quaternion(transform)
    return (
        float(timestamp),
        float(translation[0]),
        float(translation[1]),
        float(translation[2]),
        float(quat[0]),
        float(quat[1]),
        float(quat[2]),
        float(quat[3]),
    )


def write_tum_file(file_path, rows):
    with open(file_path, 'w', encoding='utf-8') as f:
        for row in rows:
            f.write(
                "{:.6f} {:.6f} {:.6f} {:.6f} {:.8f} {:.8f} {:.8f} {:.8f}\n".format(*row)
            )


def save_trajectories_tum(output_dir, buffers):
    output_dir_path = Path(output_dir)
    output_dir_path.mkdir(parents=True, exist_ok=True)
    session_name = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')

    names = {
        'hmd': 'hmd',
        'left': 'left',
        'right': 'right',
    }
    saved = {}
    for key, suffix in names.items():
        file_path = output_dir_path / f"{session_name}_{suffix}.tum"
        rows = buffers.get(key, [])
        write_tum_file(file_path, rows)
        saved[key] = (file_path, len(rows))
    return saved


def _is_ros_master_running():
    try:
        proxy = xmlrpc.client.ServerProxy('http://127.0.0.1:11311')
        code, _, _ = proxy.getSystemState('/oculus_reader')
        return code == 1
    except Exception:
        return False


class Ros1PathVisualizer:
    def __init__(self, rviz_config_path=None, auto_open_rviz=True):
        try:
            import rospy
            import nav_msgs.msg
            import geometry_msgs.msg
            import tf2_ros
        except ModuleNotFoundError as exc:
            raise RuntimeError(
                'ROS1 Python packages are not available. Install ROS1 and source your environment '
                'before running reader.py with visualization.'
            ) from exc

        self.rospy = rospy
        self.nav_msgs = nav_msgs.msg
        self.geometry_msgs = geometry_msgs.msg
        self.tf2_ros = tf2_ros
        self._roscore_process = None
        self._rviz_process = None
        self._started_roscore = False
        self._tf_broadcaster = None
        self._tf_static_broadcaster = None
        self._fixed_axes_frames = set()

        self._ensure_ros_master()
        if not rospy.core.is_initialized():
            rospy.init_node('oculus_reader', anonymous=True, disable_signals=True)

        self._tf_broadcaster = self.tf2_ros.TransformBroadcaster()
        self._tf_static_broadcaster = self.tf2_ros.StaticTransformBroadcaster()

        self.publishers = {
            'hmd': rospy.Publisher('/oculus/hmd_path', self.nav_msgs.Path, queue_size=10),
            'left': rospy.Publisher('/oculus/left_path', self.nav_msgs.Path, queue_size=10),
            'right': rospy.Publisher('/oculus/right_path', self.nav_msgs.Path, queue_size=10),
        }
        self.paths = {
            'hmd': self.nav_msgs.Path(),
            'left': self.nav_msgs.Path(),
            'right': self.nav_msgs.Path(),
        }
        for path in self.paths.values():
            path.header.frame_id = 'world'

        if auto_open_rviz:
            self._launch_rviz(rviz_config_path)

    def _ensure_ros_master(self):
        if _is_ros_master_running():
            return

        roscore_bin = shutil.which('roscore')
        if roscore_bin is None:
            raise RuntimeError('ROS master is not running and `roscore` was not found in PATH.')

        self._roscore_process = subprocess.Popen(
            [roscore_bin],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        self._started_roscore = True

        deadline = time.time() + 10.0
        while time.time() < deadline:
            if _is_ros_master_running():
                return
            time.sleep(0.2)

        raise RuntimeError('Failed to start ROS master automatically.')

    def _launch_rviz(self, rviz_config_path):
        rviz_bin = shutil.which('rviz')
        if rviz_bin is None:
            eprint('`rviz` was not found in PATH. Continue publishing topics without GUI.')
            return

        cmd = [rviz_bin]
        if rviz_config_path is not None and Path(rviz_config_path).exists():
            cmd += ['-d', str(rviz_config_path)]

        self._rviz_process = subprocess.Popen(
            cmd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

    def _build_transform_stamped(self, parent_frame, child_frame, transform, stamp):
        msg = self.geometry_msgs.TransformStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = parent_frame
        msg.child_frame_id = child_frame
        msg.transform.translation.x = float(transform[0, 3])
        msg.transform.translation.y = float(transform[1, 3])
        msg.transform.translation.z = float(transform[2, 3])
        quat = matrix_to_quaternion(transform)
        msg.transform.rotation.x = float(quat[0])
        msg.transform.rotation.y = float(quat[1])
        msg.transform.rotation.z = float(quat[2])
        msg.transform.rotation.w = float(quat[3])
        return msg

    def publish_transform(self, name, transform, timestamp):
        stamp = self.rospy.Time.from_sec(timestamp)
        pose_msg = self.geometry_msgs.PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = 'world'
        # pose_msg.header.frame_id = 'name'
        pose_msg.pose.position.x = float(transform[0, 3])
        pose_msg.pose.position.y = float(transform[1, 3])
        pose_msg.pose.position.z = float(transform[2, 3])

        quat = matrix_to_quaternion(transform)
        pose_msg.pose.orientation.x = float(quat[0])
        pose_msg.pose.orientation.y = float(quat[1])
        pose_msg.pose.orientation.z = float(quat[2])
        pose_msg.pose.orientation.w = float(quat[3])

        path_msg = self.paths[name]
        path_msg.header.stamp = stamp
        path_msg.poses.append(pose_msg)
        self.publishers[name].publish(path_msg)

    def publish_axes(self, name, world_transform, reference_world_transform, timestamp):
        stamp = self.rospy.Time.from_sec(timestamp)
        world_frame = f'{name}_world'
        end_frame = f'{name}_end'

        if name not in self._fixed_axes_frames:
            fixed_msg = self._build_transform_stamped('world', world_frame, reference_world_transform, stamp)
            self._tf_static_broadcaster.sendTransform(fixed_msg)
            self._fixed_axes_frames.add(name)

        relative_transform = np.linalg.inv(reference_world_transform) @ world_transform
        dynamic_msg = self._build_transform_stamped(world_frame, end_frame, relative_transform, stamp)
        self._tf_broadcaster.sendTransform(dynamic_msg)

    def is_shutdown(self):
        return self.rospy.is_shutdown()

    def shutdown(self):
        if self._rviz_process is not None and self._rviz_process.poll() is None:
            self._rviz_process.terminate()
        if self._started_roscore and self._roscore_process is not None and self._roscore_process.poll() is None:
            self._roscore_process.terminate()


def parse_args():
    parser = argparse.ArgumentParser(
        description='Read Oculus transforms, publish ROS Path topics, and save TUM trajectories.'
    )
    parser.add_argument('--rate', type=float, default=3.0, help='Main loop rate in Hz.')
    parser.add_argument(
        '--output-dir',
        type=str,
        default='trajectories',
        help='Directory used to store output TUM trajectories.',
    )

    parser.set_defaults(ros_viz=True, open_rviz=True, save_tum=True, print_output=True)
    parser.add_argument('--ros-viz', dest='ros_viz', action='store_true', help='Enable ROS Path publishing.')
    parser.add_argument('--no-ros-viz', dest='ros_viz', action='store_false', help='Disable ROS Path publishing.')
    parser.add_argument('--open-rviz', dest='open_rviz', action='store_true', help='Auto-open RViz window.')
    parser.add_argument('--no-open-rviz', dest='open_rviz', action='store_false', help='Do not auto-open RViz.')
    parser.add_argument('--save-tum', dest='save_tum', action='store_true', help='Save trajectories on exit.')
    parser.add_argument('--no-save-tum', dest='save_tum', action='store_false', help='Do not save trajectories.')
    parser.add_argument('--print-output', dest='print_output', action='store_true', help='Print live tuples to terminal.')
    parser.add_argument('--no-print-output', dest='print_output', action='store_false', help='Mute live tuple printing.')

    return parser.parse_args()

class OculusReader:
    def __init__(self,
            ip_address=None,
            port = 5555,
            APK_name='com.rail.oculus.teleop',
            print_FPS=False,
            run=True
        ):
        self.running = False
        self.last_transforms = {}
        self.last_buttons = {}
        self._lock = threading.Lock()
        self.tag = 'wE9ryARX'

        self.ip_address = ip_address
        self.port = port
        self.APK_name = APK_name
        self.print_FPS = print_FPS
        if self.print_FPS:
            self.fps_counter = FPSCounter()

        self.device = self.get_device()
        self.install(verbose=False)
        if run:
            self.run()

    def __del__(self):
        self.stop()

    def run(self):
        self.running = True
        self.device.shell('am start -n "com.rail.oculus.teleop/com.rail.oculus.teleop.MainActivity" -a android.intent.action.MAIN -c android.intent.category.LAUNCHER')
        self.thread = threading.Thread(target=self.device.shell, args=("logcat -T 0", self.read_logcat_by_line))
        self.thread.start()

    def stop(self):
        self.running = False
        if hasattr(self, 'thread'):
            self.thread.join()

    @staticmethod
    def _require_adb_binary():
        if shutil.which('adb') is None:
            eprint('ADB executable was not found in PATH.')
            eprint('Install it first. On Ubuntu run: sudo apt install android-tools-adb')
            eprint('Then start the server: adb start-server')
            exit(1)

    @staticmethod
    def _run_adb_command(args, check=False):
        return subprocess.run(
            ['adb'] + args,
            capture_output=True,
            text=True,
            check=check,
        )

    def _ensure_adb_server(self):
        self._require_adb_binary()
        result = self._run_adb_command(['start-server'])
        if result.returncode != 0:
            eprint('Failed to start adb server.')
            if result.stderr.strip():
                eprint(result.stderr.strip())
            exit(1)

    def get_network_device(self, client, retry=0):
        try:
            client.remote_connect(self.ip_address, self.port)
        except RuntimeError:
            self._ensure_adb_server()
            self._run_adb_command(['devices'])
            client.remote_connect(self.ip_address, self.port)
        device = client.device(self.ip_address + ':' + str(self.port))

        if device is None:
            if retry==1:
                os.system('adb tcpip ' + str(self.port))
            if retry==2:
                eprint('Make sure that device is running and is available at the IP address specified as the OculusReader argument `ip_address`.')
                eprint('Currently provided IP address:', self.ip_address)
                eprint('Run `adb shell ip route` to verify the IP address.')
                exit(1)
            else:
                return self.get_network_device(client=client, retry=retry+1)
        return device

    def get_usb_device(self, client):
        try:
            devices = client.devices()
        except RuntimeError:
            self._ensure_adb_server()
            self._run_adb_command(['devices'])
            devices = client.devices()
        for device in devices:
            if device.serial.count('.') < 3:
                return device
        eprint('Device not found. Make sure that device is running and is connected over USB')
        eprint('Run `adb devices` to verify that the device is visible.')
        exit(1)

    def get_device(self):
        self._ensure_adb_server()
        # Default is "127.0.0.1" and 5037
        client = AdbClient(host="127.0.0.1", port=5037)
        if self.ip_address is not None:
            return self.get_network_device(client)
        else:
            return self.get_usb_device(client)

    def install(self, APK_path=None, verbose=True, reinstall=False):
        try:
            installed = self.device.is_installed(self.APK_name)
            if not installed or reinstall:
                if APK_path is None:
                    APK_path = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'APK', 'teleop-debug.apk')
                success = self.device.install(APK_path, test=True, reinstall=reinstall)
                installed = self.device.is_installed(self.APK_name)
                if installed and success:
                    print('APK installed successfully.')
                else:
                    eprint('APK install failed.')
            elif verbose:
                print('APK is already installed.')
        except RuntimeError:
            eprint('Device is visible but could not be accessed.')
            eprint('Run `adb devices` to verify that the device is visible and accessible.')
            eprint('If you see "no permissions" next to the device serial, please put on the Oculus Quest and allow the access.')
            exit(1)

    def uninstall(self, verbose=True):
        try:
            installed = self.device.is_installed(self.APK_name)
            if installed:
                success = self.device.uninstall(self.APK_name)
                installed = self.device.is_installed(self.APK_name)
                if not installed and success:
                    print('APK uninstall finished.')
                    print('Please verify if the app disappeared from the list as described in "UNINSTALL.md".')
                    print('For the resolution of this issue, please follow https://github.com/Swind/pure-python-adb/issues/71.')
                else:
                    eprint('APK uninstall failed')
            elif verbose:
                print('APK is not installed.')
        except RuntimeError:
            eprint('Device is visible but could not be accessed.')
            eprint('Run `adb devices` to verify that the device is visible and accessible.')
            eprint('If you see "no permissions" next to the device serial, please put on the Oculus Quest and allow the access.')
            exit(1)

    @staticmethod
    def process_data(string):
        # raw data format:
        # l:Transform matrix of left hand (16 floats) | r:Transform matrix of right hand (16 floats) & Left buttons, R buttons
        # Left/Right buttons include Joystick(JS), Trigger(Trig), Gripper(Gripper), ...

        try:
            transforms_string, buttons_string = string.split('&')
        except ValueError:
            return None, None
        left_right_transforms_string, hmd_transforms_string = transforms_string.split('|hmd:')

        transforms = {}
        # 解析头显的变换矩阵
        hmd_transform = np.empty((4,4))
        values = hmd_transforms_string.split(' ')
        c = 0
        r = 0
        count = 0
        for value in values:
            if not value:
                continue
            hmd_transform[r][c] = float(value)
            c += 1
            if c >= 4:
                c = 0
                r += 1
            count += 1
        if count == 16:
            transforms["hmd"] = hmd_transform

        # 解析左右手柄控制器的变换矩阵
        split_transform_strings = left_right_transforms_string.split('|')
        
        for pair_string in split_transform_strings:
            # 解析左右手的变换矩阵（4x4）
            transform = np.empty((4,4))
            pair = pair_string.split(':')
            if len(pair) != 2:
                continue
            left_right_char = pair[0] # is r or l
            transform_string = pair[1]
            values = transform_string.split(' ')
            c = 0
            r = 0
            count = 0
            for value in values:
                if not value:
                    continue
                transform[r][c] = float(value)
                c += 1
                if c >= 4:
                    c = 0
                    r += 1
                count += 1
            if count == 16:
                transforms[left_right_char] = transform

        # 按钮数据解析
        buttons = parse_buttons(buttons_string)
        return transforms, buttons

    def extract_data(self, line):
        output = ''
        if self.tag in line:
            try:
                output += line.split(self.tag + ': ')[1]
            except ValueError:
                pass
        return output

    def get_transformations_and_buttons(self):
        with self._lock:
            return self.last_transforms, self.last_buttons

    def read_logcat_by_line(self, connection):
        file_obj = connection.socket.makefile()
        while self.running:
            try:
                line = file_obj.readline().strip()
                data = self.extract_data(line)
                if data:
                    transforms, buttons = OculusReader.process_data(data)
                    with self._lock:
                        self.last_transforms, self.last_buttons = transforms, buttons
                    if self.print_FPS:
                        self.fps_counter.getAndPrintFPS()
            except UnicodeDecodeError:
                pass
        file_obj.close()
        connection.close()


def main():
    args = parse_args()
    loop_period = 1.0 / max(args.rate, 1e-6)

    oculus_reader = OculusReader()
    trajectory_buffers = {
        'hmd': [],
        'left': [],
        'right': [],
    }
    axis_origins = {
        'hmd': None,
        'left': None,
        'right': None,
    }

    rviz_config_path = Path(__file__).resolve().parent / 'rviz' / 'oculus_paths.rviz'
    ros_visualizer = None
    if args.ros_viz:
        try:
            ros_visualizer = Ros1PathVisualizer(
                rviz_config_path=rviz_config_path,
                auto_open_rviz=args.open_rviz,
            )
        except RuntimeError as exc:
            eprint(str(exc))
            eprint('Continue without ROS visualization.')

    keep_running = True

    def _signal_handler(_sig, _frame):
        nonlocal keep_running
        keep_running = False

    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)

    try:
        last_out_time = None
        while keep_running:
            time.sleep(loop_period)

            transforms, buttons = oculus_reader.get_transformations_and_buttons()
            
            # 计算 dt 与频率
            current_time = time.time()
            if last_out_time is not None:
                dt = current_time - last_out_time
                freq = 1.0 / dt if dt > 0 else 0.0
                if args.print_output:
                    print(f"=== [Pose Output Rate] dt: {dt:.4f}s | Freq: {freq:.2f}Hz ===")
            last_out_time = current_time

            if args.print_output:
                print((transforms, buttons))

            if not transforms or 'hmd' not in transforms:
                continue

            timestamp = current_time
            world_hmd = transforms['hmd']
            trajectory_buffers['hmd'].append(transform_to_tum_row(timestamp, world_hmd))
            if axis_origins['hmd'] is None:
                axis_origins['hmd'] = np.array(world_hmd, copy=True)
            if ros_visualizer is not None:
                ros_visualizer.publish_transform('hmd', world_hmd, timestamp)
                ros_visualizer.publish_axes('hmd', world_hmd, axis_origins['hmd'], timestamp)
                if ros_visualizer.is_shutdown():
                    keep_running = False

            if 'l' in transforms:
                world_left = world_hmd @ transforms['l']
                trajectory_buffers['left'].append(transform_to_tum_row(timestamp, world_left))
                if axis_origins['left'] is None:
                    axis_origins['left'] = np.array(world_left, copy=True)
                if ros_visualizer is not None:
                    ros_visualizer.publish_transform('left', world_left, timestamp)
                    ros_visualizer.publish_axes('left', world_left, axis_origins['left'], timestamp)

            if 'r' in transforms:
                world_right = world_hmd @ transforms['r']
                trajectory_buffers['right'].append(transform_to_tum_row(timestamp, world_right))
                if axis_origins['right'] is None:
                    axis_origins['right'] = np.array(world_right, copy=True)
                if ros_visualizer is not None:
                    ros_visualizer.publish_transform('right', world_right, timestamp)
                    ros_visualizer.publish_axes('right', world_right, axis_origins['right'], timestamp)
    finally:
        oculus_reader.stop()
        if ros_visualizer is not None:
            ros_visualizer.shutdown()

        if args.save_tum:
            saved = save_trajectories_tum(args.output_dir, trajectory_buffers)
            print('Saved TUM trajectories:')
            print(f"hmd   -> {saved['hmd'][0]} ({saved['hmd'][1]} rows)")
            print(f"left  -> {saved['left'][0]} ({saved['left'][1]} rows)")
            print(f"right -> {saved['right'][0]} ({saved['right'][1]} rows)")


if __name__ == '__main__':
    main()
