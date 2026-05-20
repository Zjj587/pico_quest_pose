"""Standalone Pico raw pose reader.

Reads raw headset and controller poses from Pico via XRoboToolkit SDK,
without using SMPL/body-joint substitution.

Output sample format (numpy arrays):
    {
        "head_pose": np.ndarray shape (7,),   # [x, y, z, qx, qy, qz, qw]
        "left_pose": np.ndarray shape (7,),
        "right_pose": np.ndarray shape (7,),
        "timestamp_ns": int,
        "timestamp_monotonic": float,
        "dt": float,
        "fps": float,
    }

Usage:
    python gear_sonic/scripts/pico_raw_pose_reader.py
    python gear_sonic/scripts/pico_raw_pose_reader.py --hz 120 --print-hz 20
    python gear_sonic/scripts/pico_raw_pose_reader.py --auto-start-service
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
import threading
import time
import xmlrpc.client

import numpy as np


def _build_direct_sdk_client_class():
    """Build a lightweight client that directly wraps xrobotoolkit_sdk."""
    import xrobotoolkit_sdk as xrt

    class _DirectSdkXrClient:
        def __init__(self):
            xrt.init()
            print("XRoboToolkit SDK initialized (direct SDK fallback client).")

        def get_timestamp_ns(self) -> int:
            return int(xrt.get_time_stamp_ns())

        def get_pose_by_name(self, name: str):
            if name == "left_controller":
                return xrt.get_left_controller_pose()
            if name == "right_controller":
                return xrt.get_right_controller_pose()
            if name == "headset":
                return xrt.get_headset_pose()
            raise ValueError(
                f"Invalid name: {name}. Valid names are: 'left_controller', 'right_controller', 'headset'."
            )

        def close(self):
            xrt.close()

    return _DirectSdkXrClient


def _import_xr_client_class():
    """Import XrClient with repo-root and direct-SDK fallbacks."""
    last_exc = None
    try:
        from decoupled_wbc.control.teleop.device.pico.xr_client import XrClient

        return XrClient
    except Exception as exc:
        last_exc = exc
        import sys

        repo_root = Path(__file__).resolve().parents[2]
        if str(repo_root) not in sys.path:
            sys.path.insert(0, str(repo_root))
        try:
            from decoupled_wbc.control.teleop.device.pico.xr_client import XrClient

            return XrClient
        except Exception as exc:
            last_exc = exc

    try:
        return _build_direct_sdk_client_class()
    except Exception as sdk_exc:
        raise RuntimeError(
            "Failed to import Pico XR client dependencies. "
            "Please ensure your Python environment can import xrobotoolkit_sdk. "
            "Recommended: bash install_scripts/install_pico.sh"
        ) from (last_exc if last_exc is not None else sdk_exc)


def _discover_service_script(requested_path: str) -> str | None:
    """Resolve runService.sh from user path, env, common install paths, or dpkg."""
    candidates = []
    normalized = (requested_path or "").strip()
    if normalized and normalized.lower() != "auto":
        candidates.append(normalized)

    env_path = os.environ.get("XROBOTOOLKIT_SERVICE_SCRIPT")
    if env_path:
        candidates.append(env_path.strip())

    candidates.extend(
        [
            "/opt/apps/roboticsservice/runService.sh",
            "/media/zjj/Elements/CQU_ZJJ/XRoboToolkit-PC-Service/RoboticsService/Package/debPack/runService.sh",
            "/usr/local/bin/runService.sh",
        ]
    )

    seen = set()
    for cand in candidates:
        if not cand or cand in seen:
            continue
        seen.add(cand)
        if Path(cand).is_file():
            return cand

    try:
        out = subprocess.check_output(
            ["dpkg", "-L", "XRoboToolkit-PC-Service"], stderr=subprocess.STDOUT, text=True
        )
        for line in out.splitlines():
            line = line.strip()
            if re.search(r"runService\.sh$", line) and Path(line).is_file():
                return line
    except Exception:
        pass

    return None


def _sanitize_pose(raw_pose) -> np.ndarray:
    """Convert pose to fixed shape (7,) float64 and guard invalid quaternions."""
    try:
        pose = np.asarray(raw_pose, dtype=np.float64).reshape(-1)
    except Exception:
        pose = np.zeros(7, dtype=np.float64)

    if pose.shape[0] < 7:
        padded = np.zeros(7, dtype=np.float64)
        padded[: pose.shape[0]] = pose
        pose = padded
    elif pose.shape[0] > 7:
        pose = pose[:7]

    quat = pose[3:7]
    if np.allclose(quat, 0.0):
        pose[3:7] = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)

    return pose


class PicoRawPoseReader:
    """Background reader for Pico raw HMD/controller poses."""

    def __init__(
        self,
        hz: float = 120.0,
        auto_start_service: bool = False,
        service_script: str = "/opt/apps/roboticsservice/runService.sh",
    ):
        self.hz = max(1.0, float(hz))
        self.period_s = 1.0 / self.hz
        self.auto_start_service = bool(auto_start_service)
        self.service_script = service_script

        self._stop_event = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._lock = threading.Lock()

        self._xrt_client = None
        self._service_proc = None

        self._last_stamp_ns = None
        self._fps_ema = 0.0
        self._latest = None

    def start(self) -> None:
        """Start service (optional), initialize SDK client, then launch worker thread."""
        if self.auto_start_service:
            resolved_script = _discover_service_script(self.service_script)
            if resolved_script is None:
                raise FileNotFoundError(
                    "Service script not found. Please pass --service-script <path> or set "
                    "XROBOTOOLKIT_SERVICE_SCRIPT."
                )
            if resolved_script != self.service_script:
                print(f"Resolved service script: {resolved_script}")
            self.service_script = resolved_script
            self._service_proc = subprocess.Popen(["bash", self.service_script])
            # Give the service a short warm-up window before SDK init.
            time.sleep(0.5)

        try:
            xr_client_cls = _import_xr_client_class()
            self._xrt_client = xr_client_cls()
            self._thread.start()
        except Exception:
            if self._service_proc is not None:
                try:
                    self._service_proc.terminate()
                    self._service_proc.wait(timeout=1.0)
                except Exception:
                    try:
                        self._service_proc.kill()
                    except Exception:
                        pass
                self._service_proc = None
            raise

    def stop(self) -> None:
        """Stop worker and close SDK resources."""
        self._stop_event.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)

        if self._xrt_client is not None:
            try:
                self._xrt_client.close()
            except Exception:
                pass
            self._xrt_client = None

        if self._service_proc is not None:
            try:
                self._service_proc.terminate()
                self._service_proc.wait(timeout=1.0)
            except Exception:
                try:
                    self._service_proc.kill()
                except Exception:
                    pass
            self._service_proc = None

    def get_latest(self):
        """Return latest sample copy, or None before first valid frame."""
        with self._lock:
            if self._latest is None:
                return None

            return {
                "head_pose": self._latest["head_pose"].copy(),
                "left_pose": self._latest["left_pose"].copy(),
                "right_pose": self._latest["right_pose"].copy(),
                "timestamp_ns": int(self._latest["timestamp_ns"]),
                "timestamp_monotonic": float(self._latest["timestamp_monotonic"]),
                "dt": float(self._latest["dt"]),
                "fps": float(self._latest["fps"]),
            }

    def _run(self) -> None:
        """Polling loop for raw poses and timing metrics."""
        while not self._stop_event.is_set():
            t_start = time.monotonic()
            client = self._xrt_client
            if client is None:
                time.sleep(0.01)
                continue

            try:
                stamp_ns = int(client.get_timestamp_ns())
                prev_stamp_ns = self._last_stamp_ns
                if prev_stamp_ns is not None and stamp_ns == prev_stamp_ns:
                    time.sleep(0.001)
                    continue

                head_pose = _sanitize_pose(client.get_pose_by_name("headset"))
                left_pose = _sanitize_pose(client.get_pose_by_name("left_controller"))
                right_pose = _sanitize_pose(client.get_pose_by_name("right_controller"))

                dt = ((stamp_ns - prev_stamp_ns) * 1e-9) if prev_stamp_ns is not None else 0.0
                if dt > 0.0:
                    inst_fps = 1.0 / dt
                    self._fps_ema = (
                        inst_fps if self._fps_ema == 0.0 else (0.9 * self._fps_ema + 0.1 * inst_fps)
                    )

                sample = {
                    "head_pose": head_pose,
                    "left_pose": left_pose,
                    "right_pose": right_pose,
                    "timestamp_ns": stamp_ns,
                    "timestamp_monotonic": time.monotonic(),
                    "dt": dt,
                    "fps": self._fps_ema,
                }
                with self._lock:
                    self._latest = sample

                self._last_stamp_ns = stamp_ns

            except Exception:
                # Keep the worker alive during transient SDK/device glitches.
                time.sleep(0.01)

            elapsed = time.monotonic() - t_start
            if elapsed < self.period_s:
                time.sleep(self.period_s - elapsed)


def _format_pose(name: str, pose: np.ndarray) -> str:
    pose_str = np.array2string(pose, precision=4, separator=", ")
    return f"{name}={pose_str}"


def _is_default_pose(pose: np.ndarray) -> bool:
    """Heuristic for 'no tracking stream yet' pose pattern after sanitization."""
    if pose.shape[0] < 7:
        return False
    pos_default = np.allclose(pose[:3], 0.0)
    quat_default = np.allclose(pose[3:7], np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64))
    return bool(pos_default and quat_default)


def _is_no_data_sample(sample: dict) -> bool:
    """Detect whether a sample likely represents no live device data yet."""
    if int(sample["timestamp_ns"]) > 0:
        return False

    head_default = _is_default_pose(sample["head_pose"])
    left_default = _is_default_pose(sample["left_pose"])
    right_default = _is_default_pose(sample["right_pose"])
    return bool(head_default and left_default and right_default)


def _print_no_data_tips(service_script: str, auto_start_service: bool) -> None:
    print("No live Pico data detected yet (timestamp still 0 and default poses).")
    print("Checklist:")
    if auto_start_service:
        print(f"  1) Confirm service script is valid and started: {service_script}")
    else:
        print(f"  1) Start Pico service manually: bash {service_script}")
    print("  2) In headset XRoboToolKit app, set PC IP and wait for Status=WORKING")
    print("  3) Enable Tracking: Head + Controller")
    print("  4) In Data/Control, click Send")
    print("  5) Ensure headset and PC are on the same Wi-Fi")


def _is_ros_master_running() -> bool:
    try:
        master_uri = os.environ.get("ROS_MASTER_URI", "http://127.0.0.1:11311")
        proxy = xmlrpc.client.ServerProxy(master_uri)

        # Prefer getPid for a lightweight health check.
        pid_result = proxy.getPid("/pico_raw_pose_reader")
        if isinstance(pid_result, (list, tuple)) and len(pid_result) >= 1:
            return pid_result[0] == 1

        state_result = proxy.getSystemState("/pico_raw_pose_reader")
        if isinstance(state_result, (list, tuple)) and len(state_result) >= 1:
            return state_result[0] == 1
        return False
    except Exception:
        return False


class Ros1PoseVisualizer:
    """Publish Pico head/controller poses to ROS1 topics, paths and TF."""

    def __init__(
        self,
        topic_prefix: str = "/pico",
        frame_id: str = "world",
        auto_start_roscore: bool = True,
        auto_open_rviz: bool = False,
        rviz_config_path: str | None = None,
        path_max_len: int = 2000,
    ):
        try:
            import geometry_msgs.msg
            import nav_msgs.msg
            import rospy
            import tf2_ros
        except ModuleNotFoundError as exc:
            raise RuntimeError(
                "ROS1 Python packages are not available. Install ROS1 and source your ROS environment."
            ) from exc

        self.geometry_msgs = geometry_msgs.msg
        self.nav_msgs = nav_msgs.msg
        self.rospy = rospy
        self.tf2_ros = tf2_ros

        self.frame_id = frame_id
        self.path_max_len = max(1, int(path_max_len))
        self._topic_prefix = self._normalize_topic_prefix(topic_prefix)
        self._frame_ns = self._normalize_frame_ns(self._topic_prefix)

        self._roscore_process = None
        self._rviz_process = None
        self._started_roscore = False

        self._ensure_ros_master(auto_start_roscore=auto_start_roscore)

        if not rospy.core.is_initialized():
            rospy.init_node("pico_raw_pose_reader", anonymous=True, disable_signals=True)

        self.pose_topics = {
            "head": self._join_topic("head_pose"),
            "left": self._join_topic("left_pose"),
            "right": self._join_topic("right_pose"),
        }
        self.path_topics = {
            "head": self._join_topic("head_path"),
            "left": self._join_topic("left_path"),
            "right": self._join_topic("right_path"),
        }
        self.child_frames = {
            "head": f"{self._frame_ns}_head",
            "left": f"{self._frame_ns}_left",
            "right": f"{self._frame_ns}_right",
        }

        self.pose_publishers = {
            key: rospy.Publisher(topic, self.geometry_msgs.PoseStamped, queue_size=20)
            for key, topic in self.pose_topics.items()
        }
        self.path_publishers = {
            key: rospy.Publisher(topic, self.nav_msgs.Path, queue_size=10)
            for key, topic in self.path_topics.items()
        }

        self.paths = {
            key: self.nav_msgs.Path()
            for key in ("head", "left", "right")
        }
        for path in self.paths.values():
            path.header.frame_id = self.frame_id

        self.tf_broadcaster = self.tf2_ros.TransformBroadcaster()

        if auto_open_rviz:
            self._launch_rviz(rviz_config_path)

    @staticmethod
    def _normalize_topic_prefix(topic_prefix: str) -> str:
        prefix = (topic_prefix or "/pico").strip()
        if not prefix:
            prefix = "/pico"
        if not prefix.startswith("/"):
            prefix = f"/{prefix}"
        return prefix.rstrip("/") or "/pico"

    @staticmethod
    def _normalize_frame_ns(topic_prefix: str) -> str:
        ns = topic_prefix.lstrip("/").replace("/", "_")
        return ns or "pico"

    def _join_topic(self, suffix: str) -> str:
        return f"{self._topic_prefix}/{suffix}"

    def _ensure_ros_master(self, auto_start_roscore: bool) -> None:
        if _is_ros_master_running():
            return

        if not auto_start_roscore:
            raise RuntimeError(
                "ROS master is not running. Start roscore manually or remove --no-ros-auto-start-master."
            )

        roscore_bin = shutil.which("roscore")
        if roscore_bin is None:
            raise RuntimeError("ROS master is not running and `roscore` was not found in PATH.")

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
            if self._roscore_process.poll() is not None:
                break
            time.sleep(0.2)

        raise RuntimeError("Failed to start ROS master automatically.")

    def _launch_rviz(self, rviz_config_path: str | None) -> None:
        rviz_bin = shutil.which("rviz")
        if rviz_bin is None:
            print("`rviz` was not found in PATH. Continue publishing ROS topics without GUI.")
            return

        cmd = [rviz_bin]
        if rviz_config_path:
            config_path = Path(rviz_config_path)
            if config_path.exists():
                cmd += ["-d", str(config_path)]
            else:
                print(f"RViz config not found, opening default RViz layout: {rviz_config_path}")

        self._rviz_process = subprocess.Popen(
            cmd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

    def _build_pose_stamped(self, pose_7d: np.ndarray, stamp):
        msg = self.geometry_msgs.PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.pose.position.x = float(pose_7d[0])
        msg.pose.position.y = float(pose_7d[1])
        msg.pose.position.z = float(pose_7d[2])
        msg.pose.orientation.x = float(pose_7d[3])
        msg.pose.orientation.y = float(pose_7d[4])
        msg.pose.orientation.z = float(pose_7d[5])
        msg.pose.orientation.w = float(pose_7d[6])
        return msg

    def _append_and_publish_path(self, key: str, pose_msg) -> None:
        path = self.paths[key]
        path.header.stamp = pose_msg.header.stamp
        poses = list(path.poses) if path.poses is not None else []
        poses.append(pose_msg)
        if len(poses) > self.path_max_len:
            poses = poses[-self.path_max_len :]
        path.poses = poses
        self.path_publishers[key].publish(path)

    def _publish_tf(self, key: str, pose_7d: np.ndarray, stamp) -> None:
        tf_msg = self.geometry_msgs.TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.frame_id
        tf_msg.child_frame_id = self.child_frames[key]
        tf_msg.transform.translation.x = float(pose_7d[0])
        tf_msg.transform.translation.y = float(pose_7d[1])
        tf_msg.transform.translation.z = float(pose_7d[2])
        tf_msg.transform.rotation.x = float(pose_7d[3])
        tf_msg.transform.rotation.y = float(pose_7d[4])
        tf_msg.transform.rotation.z = float(pose_7d[5])
        tf_msg.transform.rotation.w = float(pose_7d[6])
        self.tf_broadcaster.sendTransform(tf_msg)

    def publish_sample(self, sample: dict) -> None:
        ts_ns = int(sample.get("timestamp_ns", 0))
        if ts_ns > 0:
            stamp = self.rospy.Time.from_sec(ts_ns * 1e-9)
        else:
            stamp = self.rospy.Time.from_sec(float(sample.get("timestamp_monotonic", time.monotonic())))

        pose_data = {
            "head": sample["head_pose"],
            "left": sample["left_pose"],
            "right": sample["right_pose"],
        }

        for key, pose_7d in pose_data.items():
            pose_msg = self._build_pose_stamped(pose_7d, stamp)
            self.pose_publishers[key].publish(pose_msg)
            self._append_and_publish_path(key, pose_msg)
            self._publish_tf(key, pose_7d, stamp)

    def describe(self) -> list[str]:
        lines = [
            f"ROS frame_id: {self.frame_id}",
            f"ROS pose topics: {self.pose_topics}",
            f"ROS path topics: {self.path_topics}",
            f"ROS child frames: {self.child_frames}",
        ]
        return lines

    def shutdown(self) -> None:
        if self._rviz_process is not None and self._rviz_process.poll() is None:
            self._rviz_process.terminate()

        if self._started_roscore and self._roscore_process is not None:
            if self._roscore_process.poll() is None:
                self._roscore_process.terminate()


class TumTrajectoryWriter:
    """Save Pico poses to TUM trajectory format files."""

    def __init__(self, output_dir: str):
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        
        self.file_head = open(self.output_dir / "head.tum", "w")
        self.file_left = open(self.output_dir / "left.tum", "w")
        self.file_right = open(self.output_dir / "right.tum", "w")
        
        self.row_count = 0
        print(f"TUM trajectory writer initialized in: {self.output_dir}")

    def write_sample(self, sample: dict):
        # Always use absolute Epoch time for perfectly synchronized validation with EVO
        ts_sec = time.time()
            
        def _format_tum_line(ts, pose):
            pose_str = " ".join(f"{x:.6f}" for x in pose)
            return f"{ts:.6f} {pose_str}\n"

        self.file_head.write(_format_tum_line(ts_sec, sample["head_pose"]))
        self.file_left.write(_format_tum_line(ts_sec, sample["left_pose"]))
        self.file_right.write(_format_tum_line(ts_sec, sample["right_pose"]))
        
        self.row_count += 1

    def close(self):
        self.file_head.close()
        self.file_left.close()
        self.file_right.close()
        print(f"head  -> {self.output_dir / 'head.tum'} ({self.row_count} rows)")
        print(f"left  -> {self.output_dir / 'left.tum'} ({self.row_count} rows)")
        print(f"right -> {self.output_dir / 'right.tum'} ({self.row_count} rows)")


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Read Pico raw HMD/controller poses.")
    parser.add_argument(
        "--hz",
        type=float,
        default=120.0,
        help="Reader polling frequency in Hz (default: 120)",
    )
    parser.add_argument(
        "--print-hz",
        type=float,
        default=10.0,
        help="Console print frequency in Hz (default: 10)",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Run duration in seconds; 0 means run forever (default: 0)",
    )
    parser.add_argument(
        "--auto-start-service",
        action="store_true",
        help="Start /opt/apps/roboticsservice/runService.sh before reading",
    )
    parser.add_argument(
        "--service-script",
        type=str,
        default="/opt/apps/roboticsservice/runService.sh",
        help="Path to Pico service script (or 'auto' to search common locations)",
    )
    parser.add_argument(
        "--no-data-warn-seconds",
        type=float,
        default=3.0,
        help="Warn if no live data is detected for this many seconds (default: 3)",
    )
    parser.add_argument(
        "--require-live-data",
        action="store_true",
        help="Exit with non-zero code if no live data arrives within live-data-timeout",
    )
    parser.add_argument(
        "--live-data-timeout",
        type=float,
        default=10.0,
        help="Timeout in seconds for --require-live-data (default: 10)",
    )
    parser.add_argument(
        "--ros-viz",
        action="store_true",
        default=True,
        help="Publish ROS1 Pose/Path/TF topics for RViz visualization",
    )
    parser.add_argument(
        "--ros-topic-prefix",
        type=str,
        default="/pico",
        help="ROS topic prefix for published pose/path topics (default: /pico)",
    )
    parser.add_argument(
        "--ros-frame-id",
        type=str,
        default="world",
        help="ROS frame_id used by PoseStamped/Path/TF parent frame (default: world)",
    )
    parser.add_argument(
        "--ros-open-rviz",
        action="store_true",
        default=True,
        help="Auto-open RViz when ROS visualization is enabled",
    )
    parser.add_argument(
        "--ros-rviz-config",
        type=str,
        default=str(Path(__file__).resolve().parent / "rviz" / "pico.rviz"),
        help="Optional RViz config file path",
    )
    parser.add_argument(
        "--ros-path-max-len",
        type=int,
        default=2000,
        help="Maximum number of poses kept in each Path topic (default: 2000)",
    )
    parser.add_argument(
        "--no-ros-auto-start-master",
        action="store_true",
        help="Disable automatic roscore start when ROS master is not running",
    )
    parser.add_argument(
        "--save-tum",
        action="store_true",
        default=True,
        help="Save raw poses to TUM trajectory format txt files",
    )
    parser.add_argument(
        "--tum-output-dir",
        type=str,
        default="tum_trajectories",
        help="Output directory for TUM trajectory files (default: tum_trajectories)",
    )
    return parser.parse_args()


def main() -> None:
    args = _parse_args()
    print_period = 1.0 / max(1e-3, float(args.print_hz))
    start_time = time.monotonic()
    last_print = 0.0
    has_live_data = False
    warned_no_data = False
    ros_visualizer = None
    ros_publish_error_reported = False
    last_processed_ts = None

    reader = PicoRawPoseReader(
        hz=args.hz,
        auto_start_service=args.auto_start_service,
        service_script=args.service_script,
    )

    exit_code = 0
    tum_writer = None
    try:
        reader.start()
        print(
            f"PicoRawPoseReader started: hz={args.hz:.1f}, print_hz={args.print_hz:.1f}, "
            f"auto_start_service={args.auto_start_service}"
        )
        
        if args.save_tum:
            time_str = time.strftime("%Y%m%d_%H%M%S", time.localtime())
            tum_dir = f"{args.tum_output_dir}_{time_str}"
            tum_writer = TumTrajectoryWriter(output_dir=tum_dir)

        if args.ros_viz:
            rviz_config = args.ros_rviz_config.strip() or None
            ros_visualizer = Ros1PoseVisualizer(
                topic_prefix=args.ros_topic_prefix,
                frame_id=args.ros_frame_id,
                auto_start_roscore=not args.no_ros_auto_start_master,
                auto_open_rviz=args.ros_open_rviz,
                rviz_config_path=rviz_config,
                path_max_len=args.ros_path_max_len,
            )
            print("ROS1 visualization publisher started.")
            for line in ros_visualizer.describe():
                print("  " + line)

        while True:
            now = time.monotonic()
            if args.duration > 0 and (now - start_time) >= float(args.duration):
                break

            sample = reader.get_latest()
            if sample is None:
                time.sleep(0.01)
                continue

            current_ts = sample["timestamp_ns"]
            if last_processed_ts is not None and current_ts == last_processed_ts:
                time.sleep(0.001)
                continue
            last_processed_ts = current_ts

            no_data = _is_no_data_sample(sample)
            if not no_data and not has_live_data:
                has_live_data = True
                print("Live Pico data stream detected.")

            elapsed_s = now - start_time
            if no_data and not warned_no_data and elapsed_s >= float(args.no_data_warn_seconds):
                _print_no_data_tips(args.service_script, args.auto_start_service)
                warned_no_data = True

            if (
                args.require_live_data
                and not has_live_data
                and elapsed_s >= max(0.0, float(args.live_data_timeout))
            ):
                exit_code = 2
                print(
                    "No live Pico data before timeout. "
                    "Use --auto-start-service or verify headset app connection."
                )
                break

            if (now - last_print) >= print_period:
                ts = sample["timestamp_ns"]
                fps = sample["fps"]
                dt_ms = sample["dt"] * 1000.0
                status = "NO_DATA" if no_data else "LIVE"
                print(f"[{status}] [ts={ts}] dt={dt_ms:.2f}ms fps={fps:.2f}")
                print("  " + _format_pose("head_pose", sample["head_pose"]))
                print("  " + _format_pose("left_pose", sample["left_pose"]))
                print("  " + _format_pose("right_pose", sample["right_pose"]))
                last_print = now

            if ros_visualizer is not None and not no_data:
                try:
                    ros_visualizer.publish_sample(sample)
                except Exception as ros_exc:
                    if not ros_publish_error_reported:
                        ros_publish_error_reported = True
                        print(f"ROS publish error (suppressed afterwards): {ros_exc}")

            if tum_writer is not None and not no_data:
                tum_writer.write_sample(sample)

            time.sleep(0.001)

    except KeyboardInterrupt:
        print("Interrupted by user.")
    except Exception as e:
        exit_code = 1
        print(f"Startup/runtime error: {e}")
    finally:
        reader.stop()
        if ros_visualizer is not None:
            ros_visualizer.shutdown()
        if tum_writer is not None:
            tum_writer.close()
        print("PicoRawPoseReader stopped.")

    if exit_code != 0:
        raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
