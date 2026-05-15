#!/usr/bin/env python3
"""Desktop launcher for the Passion navigation startup scripts."""

from __future__ import annotations

import os
import math
import queue
import shlex
import signal
import subprocess
import threading
import textwrap
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
from tkinter.scrolledtext import ScrolledText

try:
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
except ImportError:
    rclpy = None
    TwistStamped = None
    Odometry = None


WORKSPACE_DIR = Path("/home/nuc/rm_2026")
BRINGUP_DIR = WORKSPACE_DIR / "src/navigation/pb2025_sentry_nav/pb2025_nav_bringup"
START_PASSION_1 = Path("/home/nuc/start_passion_1")
START_PASSION_2 = Path("/home/nuc/start_passion_2")
START_PASSION_3 = Path("/home/nuc/start_passion_3")
DECISION_BT_OPTIONS = (
    ("第一进攻点巡逻补给", "rmuc_2025_first_attack_patrol.xml"),
    ("三点巡逻补给", "rmuc_2025_three_point_patrol.xml"),
    ("保守巡逻", "rmuc_2025_conservative.xml"),
    ("激进进攻", "rmuc_2025_aggressive.xml"),
)
PARAMS_OPTIONS = (
    ("COD 风格 MPPI", BRINGUP_DIR / "config/reality/nav2_params_mppi_cod_style.yaml"),
    ("SCURM 风格 MPPI", BRINGUP_DIR / "config/reality/nav2_params_mppi_scurm_style.yaml"),
)
CUSTOM_PARAMS_LABEL = "自定义"
DEFAULT_WORLD = "scans"
DEFAULT_PARAMS = PARAMS_OPTIONS[0][1]
P3_INITIAL_POSE_BY_WORLD: dict[str, tuple[str, str, str]] = {
    "scans": ("0.0", "0.0", "0.0"),
    "RMUC_2026_new": ("0.5", "10.5", "0.0"),
}
MAP_EXPORT_DIR = Path("/home/nuc/maps")
ROSBAG_DIR = Path("/home/nuc/rosbags")
DEFAULT_MAP_DIR = BRINGUP_DIR / "map/reality"
DEFAULT_PCD_DIR = BRINGUP_DIR / "pcd/reality"
SMALL_POINT_LIO_PCD = WORKSPACE_DIR / "src/navigation/pb2025_sentry_nav/small_point_lio/pcd/scan.pcd"
NAMESPACE = "red_standard_robot1"
ODOMETRY_TOPIC = "aft_mapped_to_init"
MANUAL_POSE_DELTA_TOPIC = "manual_pose_delta"
BODY_DELTA_FRAME = "base_link"
ODOM_DELTA_FRAME = "camera_init"
NUDGE_REPEAT_MS = 160
STARTUP_SWITCH_TIMEOUT_SEC = 8.0
STOP_TIMEOUT_SEC = 6.0
ROSBAG_REQUIRED_TOPICS = (
    f"/{NAMESPACE}/livox/lidar",
    f"/{NAMESPACE}/livox/imu",
    f"/{NAMESPACE}/tf",
    f"/{NAMESPACE}/tf_static",
)
ROSBAG_OPTIONAL_TOPICS = ("/clock",)
ROSBAG_PLAYBACK_TOPICS = (
    f"/{NAMESPACE}/livox/lidar",
    f"/{NAMESPACE}/livox/imu",
)

ROS_SETUP = """
export ROS_LOCALHOST_ONLY=0
source /opt/ros/humble/setup.bash
source /home/nuc/rm_2026/.local_apt/setup.bash
source /home/nuc/rm_2026/install/setup.bash
"""


class PassionLauncherApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("Passion 启动器")
        self.root.geometry("980x880")

        self.process: subprocess.Popen[str] | None = None
        self.process_mode = ""
        self.rosbag_process: subprocess.Popen[str] | None = None
        self.rosbag_path: Path | None = None
        self.rosbag_play_process: subprocess.Popen[str] | None = None
        self.rosbag_play_path: Path | None = None
        self.rosbag_play_paused = False
        self.log_queue: queue.Queue[str] = queue.Queue()
        self.ros_node = None
        self.ros_spin_thread: threading.Thread | None = None
        self.manual_pose_publisher = None
        self.odom_subscription = None
        self.latest_odometry: Odometry | None = None
        self.repeat_nudge_after_id: str | None = None
        self.repeat_nudge_delta: tuple[float, float, float] | None = None

        self.world_var = tk.StringVar(value=DEFAULT_WORLD)
        self.params_var = tk.StringVar(value=str(DEFAULT_PARAMS))
        self.params_preset_var = tk.StringVar(value=PARAMS_OPTIONS[0][0])
        self.prior_pcd_var = tk.StringVar(value="")
        self.software_gl_var = tk.BooleanVar(value=False)
        self.auto_relocalization_var = tk.BooleanVar(value=True)
        self.start_decision_var = tk.BooleanVar(value=True)
        self.decision_bt_var = tk.StringVar(value=DECISION_BT_OPTIONS[0][0])
        self.localhost_only_var = tk.BooleanVar(value=False)
        self.initial_x_var = tk.StringVar(value="0.0")
        self.initial_y_var = tk.StringVar(value="0.0")
        self.initial_yaw_deg_var = tk.StringVar(value="0.0")
        self.status_var = tk.StringVar(value="就绪")
        self.pose_status_var = tk.StringVar(value="未收到里程计")
        self.adjust_frame_var = tk.StringVar(value="body")
        self.translation_step_var = tk.StringVar(value="0.05")
        self.rotation_step_var = tk.StringVar(value="2")
        self.keyboard_adjust_var = tk.BooleanVar(value=False)

        self._build_ui()
        self.world_var.trace_add("write", self._on_world_changed)
        self.params_preset_var.trace_add("write", self._on_params_preset_changed)
        self._apply_world_initial_pose(show_status=False)
        self._start_ros_bridge()
        self._drain_log_queue()
        self.root.bind_all("<KeyPress>", self._on_key_press)
        signal.signal(signal.SIGTERM, self._handle_process_signal)
        signal.signal(signal.SIGINT, self._handle_process_signal)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self) -> None:
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(1, weight=1)

        top = ttk.Frame(self.root, padding=12)
        top.grid(row=0, column=0, sticky="nsew")
        top.columnconfigure(1, weight=1)

        ttk.Label(top, text="地图名").grid(row=0, column=0, sticky="w", pady=4)
        ttk.Entry(top, textvariable=self.world_var).grid(row=0, column=1, sticky="ew", pady=4)

        ttk.Label(top, text="参数方案/YAML").grid(row=1, column=0, sticky="w", pady=4)
        params_row = ttk.Frame(top)
        params_row.grid(row=1, column=1, sticky="ew", pady=4)
        params_row.columnconfigure(1, weight=1)
        ttk.Combobox(
            params_row,
            textvariable=self.params_preset_var,
            values=[label for label, _path in PARAMS_OPTIONS] + [CUSTOM_PARAMS_LABEL],
            width=18,
            state="readonly",
        ).grid(row=0, column=0, sticky="w")
        ttk.Entry(params_row, textvariable=self.params_var).grid(row=0, column=1, sticky="ew", padx=(8, 0))
        ttk.Button(top, text="浏览", command=self._browse_params).grid(row=1, column=2, padx=(8, 0), pady=4)

        ttk.Label(top, text="先验 PCD").grid(row=2, column=0, sticky="w", pady=4)
        ttk.Entry(top, textvariable=self.prior_pcd_var).grid(row=2, column=1, sticky="ew", pady=4)
        ttk.Button(top, text="浏览", command=self._browse_pcd).grid(row=2, column=2, padx=(8, 0), pady=4)

        initial_pose = ttk.Frame(top)
        initial_pose.grid(row=3, column=0, columnspan=3, sticky="ew", pady=(4, 6))
        ttk.Label(initial_pose, text="P3 初始位姿").grid(row=0, column=0, sticky="w", padx=(0, 8))
        ttk.Label(initial_pose, text="x").grid(row=0, column=1, sticky="w")
        ttk.Entry(initial_pose, textvariable=self.initial_x_var, width=8).grid(row=0, column=2, sticky="w", padx=(4, 12))
        ttk.Label(initial_pose, text="y").grid(row=0, column=3, sticky="w")
        ttk.Entry(initial_pose, textvariable=self.initial_y_var, width=8).grid(row=0, column=4, sticky="w", padx=(4, 12))
        ttk.Label(initial_pose, text="yaw deg").grid(row=0, column=5, sticky="w")
        ttk.Entry(initial_pose, textvariable=self.initial_yaw_deg_var, width=8).grid(row=0, column=6, sticky="w", padx=(4, 12))
        ttk.Button(initial_pose, text="地图默认", command=self._apply_world_initial_pose).grid(row=0, column=7, sticky="w", padx=(0, 8))
        ttk.Button(initial_pose, text="填当前", command=self._fill_initial_pose_from_odometry).grid(row=0, column=8, sticky="w")

        options = ttk.Frame(top)
        options.grid(row=4, column=0, columnspan=3, sticky="w", pady=(8, 6))
        ttk.Checkbutton(options, text="软件渲染 GL", variable=self.software_gl_var).grid(row=0, column=0, padx=(0, 16))
        ttk.Checkbutton(options, text="P1 自动重定位", variable=self.auto_relocalization_var).grid(row=0, column=1, padx=(0, 16))
        ttk.Checkbutton(options, text="P1 启动决策栈", variable=self.start_decision_var).grid(row=0, column=2, padx=(0, 16))
        ttk.Checkbutton(options, text="P2 仅本机 ROS", variable=self.localhost_only_var).grid(row=0, column=3)
        ttk.Label(options, text="上场行为树").grid(row=1, column=0, sticky="w", pady=(8, 0))
        ttk.Combobox(
            options,
            textvariable=self.decision_bt_var,
            values=[label for label, _filename in DECISION_BT_OPTIONS],
            width=22,
            state="readonly",
        ).grid(row=1, column=1, columnspan=2, sticky="w", pady=(8, 0))

        hints = ttk.Label(
            top,
            text=(
                "完整流程: 1 启动 Passion 2 -> 2 开始录包 -> 3 保存栅格 -> 4 保存点云 -> 5 安装默认地图 -> 6 停止当前 -> 7 启动 Passion 1 -> 8 检查链路\n"
                "无先验图模式: 填 P3 初始位姿 -> 启动 Passion 3；P3 不使用先验 PCD，直接按初始位姿初始化 LIO。\n"
                "上场行为树/参数: P1/P3 勾选“启动决策栈”后，会启动下拉框选择的行为树 XML；参数方案会作为导航参数 YAML 传入。\n"
                "录包建图: 录包建图启动(use_sim_time) -> 选择录包 -> 模拟建图播放(--clock) -> 等轨迹走完 -> 3 保存栅格 -> 4 保存点云。\n"
                "栅格会保存到 /home/nuc/maps；安装时会复制为 pb2025_nav_bringup/map/reality/<地图名>.yaml/.pgm。\n"
                "点云会从 small_point_lio/pcd/scan.pcd 复制为 pb2025_nav_bringup/pcd/reality/<地图名>.pcd；rosbag 会保存到 /home/nuc/rosbags，录制 Livox 点云/IMU、TF 和 /clock。"
            ),
            justify="left",
        )
        hints.grid(row=5, column=0, columnspan=3, sticky="w", pady=(4, 8))

        buttons = ttk.Frame(top)
        buttons.grid(row=6, column=0, columnspan=3, sticky="w")
        ttk.Button(buttons, text="1 启动 Passion 2", command=self.start_passion_2).grid(row=0, column=0, padx=(0, 8), pady=(0, 6))
        ttk.Button(buttons, text="2 开始录包", command=self.start_rosbag_recording).grid(row=0, column=1, padx=(0, 8), pady=(0, 6))
        ttk.Button(buttons, text="停止录包", command=self.stop_rosbag_recording).grid(row=0, column=2, padx=(0, 8), pady=(0, 6))
        ttk.Button(buttons, text="3 保存栅格", command=self.save_grid_map).grid(row=0, column=3, padx=(0, 8), pady=(0, 6))
        ttk.Button(buttons, text="4 保存点云", command=self.save_pointcloud_map).grid(row=0, column=4, padx=(0, 8), pady=(0, 6))
        ttk.Button(buttons, text="5 安装默认地图", command=self.install_default_maps).grid(row=1, column=0, padx=(0, 8))
        ttk.Button(buttons, text="6 停止当前", command=self.stop_current).grid(row=1, column=1, padx=(0, 8))
        ttk.Button(buttons, text="7 启动 Passion 1", command=self.start_passion_1).grid(row=1, column=2, padx=(0, 8))
        ttk.Button(buttons, text="P3 无先验启动", command=self.start_passion_3).grid(row=1, column=3, padx=(0, 8))
        ttk.Button(buttons, text="8 检查链路", command=self.check_navigation).grid(row=1, column=4, padx=(0, 8))
        ttk.Button(buttons, text="清空日志", command=self.clear_log).grid(row=1, column=5, padx=(0, 8))
        ttk.Button(buttons, text="录包建图启动", command=self.start_bag_mapping).grid(row=2, column=0, padx=(0, 8), pady=(6, 0))
        ttk.Button(buttons, text="选择录包", command=self._browse_rosbag_playback).grid(row=2, column=1, padx=(0, 8), pady=(6, 0))
        ttk.Button(buttons, text="模拟建图播放", command=self.start_rosbag_playback).grid(row=2, column=2, padx=(0, 8), pady=(6, 0))
        ttk.Button(buttons, text="暂停播放", command=self.pause_rosbag_playback).grid(row=2, column=3, padx=(0, 8), pady=(6, 0))
        ttk.Button(buttons, text="继续播放", command=self.resume_rosbag_playback).grid(row=2, column=4, padx=(0, 8), pady=(6, 0))
        ttk.Button(buttons, text="停止播放", command=self.stop_rosbag_playback).grid(row=2, column=5, padx=(0, 8), pady=(6, 0))

        nudge = ttk.LabelFrame(top, text="定位微调", padding=8)
        nudge.grid(row=7, column=0, columnspan=3, sticky="ew", pady=(10, 4))
        for col in range(8):
            nudge.columnconfigure(col, weight=0)
        nudge.columnconfigure(7, weight=1)

        ttk.Label(nudge, text="当前位姿").grid(row=0, column=0, sticky="w", padx=(0, 8), pady=(0, 6))
        ttk.Label(nudge, textvariable=self.pose_status_var).grid(row=0, column=1, columnspan=7, sticky="w", pady=(0, 6))

        ttk.Radiobutton(nudge, text="车体系", value="body", variable=self.adjust_frame_var).grid(row=1, column=0, sticky="w", padx=(0, 8))
        ttk.Radiobutton(nudge, text="地图系", value="odom", variable=self.adjust_frame_var).grid(row=1, column=1, sticky="w", padx=(0, 16))
        ttk.Label(nudge, text="平移步长").grid(row=1, column=2, sticky="w")
        ttk.Combobox(
            nudge,
            textvariable=self.translation_step_var,
            values=("0.01", "0.02", "0.05", "0.10", "0.20"),
            width=6,
            state="readonly",
        ).grid(row=1, column=3, sticky="w", padx=(4, 12))
        ttk.Label(nudge, text="旋转步长").grid(row=1, column=4, sticky="w")
        ttk.Combobox(
            nudge,
            textvariable=self.rotation_step_var,
            values=("0.5", "1", "2", "5", "10"),
            width=6,
            state="readonly",
        ).grid(row=1, column=5, sticky="w", padx=(4, 12))
        ttk.Checkbutton(nudge, text="键盘微调", variable=self.keyboard_adjust_var).grid(row=1, column=6, sticky="w")

        self._make_nudge_button(nudge, "前 W", 1.0, 0.0, 0.0).grid(row=2, column=1, padx=3, pady=(8, 0))
        self._make_nudge_button(nudge, "左 A", 0.0, 1.0, 0.0).grid(row=3, column=0, padx=3, pady=3)
        self._make_nudge_button(nudge, "后 S", -1.0, 0.0, 0.0).grid(row=3, column=1, padx=3, pady=3)
        self._make_nudge_button(nudge, "右 D", 0.0, -1.0, 0.0).grid(row=3, column=2, padx=3, pady=3)
        self._make_nudge_button(nudge, "左旋 Q", 0.0, 0.0, 1.0).grid(row=3, column=3, padx=(18, 3), pady=3)
        self._make_nudge_button(nudge, "右旋 E", 0.0, 0.0, -1.0).grid(row=3, column=4, padx=3, pady=3)

        ttk.Label(top, textvariable=self.status_var).grid(row=8, column=0, columnspan=3, sticky="w", pady=(8, 0))

        log_frame = ttk.Frame(self.root, padding=(12, 0, 12, 12))
        log_frame.grid(row=1, column=0, sticky="nsew")
        log_frame.columnconfigure(0, weight=1)
        log_frame.rowconfigure(0, weight=1)

        self.log_text = ScrolledText(log_frame, wrap="word", font=("Monospace", 10))
        self.log_text.grid(row=0, column=0, sticky="nsew")
        self.log_text.configure(state="disabled")

    def _browse_params(self) -> None:
        path = filedialog.askopenfilename(
            title="选择参数 YAML",
            initialdir=str(DEFAULT_PARAMS.parent),
            filetypes=[("YAML", "*.yaml *.yml"), ("All files", "*")],
        )
        if path:
            self.params_var.set(path)
            self._sync_params_preset_from_path(path)

    def _params_preset_path(self, label: str) -> Path | None:
        for option_label, path in PARAMS_OPTIONS:
            if option_label == label:
                return path
        return None

    def _on_params_preset_changed(self, *_args: object) -> None:
        path = self._params_preset_path(self.params_preset_var.get().strip())
        if path is not None:
            self.params_var.set(str(path))
            self.status_var.set(f"已选择参数方案: {self.params_preset_var.get().strip()}")

    def _sync_params_preset_from_path(self, path: str) -> None:
        selected = Path(path).expanduser().resolve(strict=False)
        for label, preset_path in PARAMS_OPTIONS:
            if selected == preset_path.expanduser().resolve(strict=False):
                self.params_preset_var.set(label)
                return
        self.params_preset_var.set(CUSTOM_PARAMS_LABEL)

    def _browse_pcd(self) -> None:
        path = filedialog.askopenfilename(
            title="选择先验 PCD",
            initialdir=str((BRINGUP_DIR / "pcd/reality")),
            filetypes=[("PCD", "*.pcd"), ("All files", "*")],
        )
        if path:
            self.prior_pcd_var.set(path)

    def _browse_rosbag_playback(self) -> None:
        path = filedialog.askdirectory(
            title="选择 rosbag 目录",
            initialdir=str(ROSBAG_DIR),
        )
        if not path:
            return

        bag_path = Path(path)
        if not (bag_path / "metadata.yaml").is_file():
            candidates = [
                child
                for child in bag_path.iterdir()
                if child.is_dir() and self._rosbag_message_count(child) > 0
            ]
            if not candidates:
                messagebox.showerror("录包目录错误", f"选择的目录里没有可播放的非空 ROS 2 bag:\n{bag_path}")
                return
            bag_path = max(candidates, key=lambda child: (child / "metadata.yaml").stat().st_mtime)
            self._enqueue(f"[rosbag play] 选择的是录包总目录，自动使用最新录包: {bag_path}")
        elif self._rosbag_message_count(bag_path) <= 0:
            messagebox.showerror("录包为空", f"这个 ROS 2 bag 没有消息，不能播放:\n{bag_path}")
            return

        self.rosbag_play_path = bag_path
        self.status_var.set(f"已选择录包: {bag_path.name}")
        self._enqueue(f"[rosbag play] 已选择录包: {bag_path}")

    def _append_log(self, text: str) -> None:
        self.log_text.configure(state="normal")
        self.log_text.insert("end", text)
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def _drain_log_queue(self) -> None:
        while True:
            try:
                line = self.log_queue.get_nowait()
            except queue.Empty:
                break
            self._append_log(line)

        self.root.after(120, self._drain_log_queue)

    def _enqueue(self, text: str) -> None:
        self.log_queue.put(text if text.endswith("\n") else f"{text}\n")

    def clear_log(self) -> None:
        self.log_text.configure(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.configure(state="disabled")

    def _start_ros_bridge(self) -> None:
        if rclpy is None or TwistStamped is None or Odometry is None:
            self._enqueue("[manual] rclpy/ROS 消息包不可用，定位微调面板只能显示 UI。")
            return

        try:
            if not rclpy.ok():
                rclpy.init(args=None)
            self.ros_node = rclpy.create_node(f"passion_launcher_ui_{os.getpid()}", namespace=NAMESPACE)
            self.manual_pose_publisher = self.ros_node.create_publisher(TwistStamped, MANUAL_POSE_DELTA_TOPIC, 10)
            self.odom_subscription = self.ros_node.create_subscription(Odometry, ODOMETRY_TOPIC, self._on_odometry, 10)
            self.ros_spin_thread = threading.Thread(target=self._spin_ros, daemon=True)
            self.ros_spin_thread.start()
            self._enqueue(
                f"[manual] 已连接 ROS: /{NAMESPACE}/{ODOMETRY_TOPIC} -> /{NAMESPACE}/{MANUAL_POSE_DELTA_TOPIC}"
            )
        except Exception as ex:
            self._enqueue(f"[manual] ROS 微调节点启动失败: {ex}")

    def _spin_ros(self) -> None:
        try:
            rclpy.spin(self.ros_node)
        except Exception as ex:
            if rclpy is not None and rclpy.ok():
                self._enqueue(f"[manual] ROS spin 退出: {ex}")

    def _on_odometry(self, msg: Odometry) -> None:
        self.latest_odometry = msg
        yaw = self._yaw_from_quaternion(msg.pose.pose.orientation)
        text = (
            f"x={msg.pose.pose.position.x:.3f}  "
            f"y={msg.pose.pose.position.y:.3f}  "
            f"yaw={math.degrees(yaw):.2f} deg"
        )
        self.root.after(0, lambda: self.pose_status_var.set(text))

    @staticmethod
    def _yaw_from_quaternion(q) -> float:
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _fill_initial_pose_from_odometry(self) -> None:
        if self.latest_odometry is None:
            messagebox.showinfo("暂无里程计", "还没有收到当前位姿，不能自动填入。")
            return

        pose = self.latest_odometry.pose.pose
        yaw = self._yaw_from_quaternion(pose.orientation)
        self.initial_x_var.set(f"{pose.position.x:.3f}")
        self.initial_y_var.set(f"{pose.position.y:.3f}")
        self.initial_yaw_deg_var.set(f"{math.degrees(yaw):.2f}")
        self.status_var.set("已从当前里程计填入 P3 初始位姿")

    def _on_world_changed(self, *_args: object) -> None:
        self._apply_world_initial_pose(show_status=False)

    def _apply_world_initial_pose(self, show_status: bool = True) -> None:
        world = self.world_var.get().strip()
        pose = P3_INITIAL_POSE_BY_WORLD.get(world)
        if pose is None:
            if show_status:
                self.status_var.set(f"地图 {world or '(空)'} 未配置 P3 默认位姿")
            return

        x, y, yaw_deg = pose
        self.initial_x_var.set(x)
        self.initial_y_var.set(y)
        self.initial_yaw_deg_var.set(yaw_deg)
        if show_status:
            self.status_var.set(f"已填入 {world} 的 P3 默认初始位姿")

    def _make_nudge_button(self, parent: ttk.Frame, text: str, dx_scale: float, dy_scale: float, yaw_scale: float) -> ttk.Button:
        button = ttk.Button(parent, text=text)
        button.bind("<ButtonPress-1>", lambda _event: self._start_repeating_nudge(dx_scale, dy_scale, yaw_scale))
        button.bind("<ButtonRelease-1>", lambda _event: self._stop_repeating_nudge())
        button.bind("<Leave>", lambda _event: self._stop_repeating_nudge())
        return button

    def _translation_step(self) -> float:
        try:
            return float(self.translation_step_var.get())
        except ValueError:
            self.translation_step_var.set("0.05")
            return 0.05

    def _rotation_step_rad(self) -> float:
        try:
            return math.radians(float(self.rotation_step_var.get()))
        except ValueError:
            self.rotation_step_var.set("2")
            return math.radians(2.0)

    def _scaled_delta(self, dx_scale: float, dy_scale: float, yaw_scale: float) -> tuple[float, float, float]:
        return (
            dx_scale * self._translation_step(),
            dy_scale * self._translation_step(),
            yaw_scale * self._rotation_step_rad(),
        )

    def _start_repeating_nudge(self, dx_scale: float, dy_scale: float, yaw_scale: float) -> None:
        self._stop_repeating_nudge()
        self.repeat_nudge_delta = (dx_scale, dy_scale, yaw_scale)
        self._publish_scaled_nudge(dx_scale, dy_scale, yaw_scale)
        self.repeat_nudge_after_id = self.root.after(NUDGE_REPEAT_MS, self._repeat_nudge)

    def _repeat_nudge(self) -> None:
        if self.repeat_nudge_delta is None:
            return
        self._publish_scaled_nudge(*self.repeat_nudge_delta)
        self.repeat_nudge_after_id = self.root.after(NUDGE_REPEAT_MS, self._repeat_nudge)

    def _stop_repeating_nudge(self) -> None:
        if self.repeat_nudge_after_id is not None:
            self.root.after_cancel(self.repeat_nudge_after_id)
            self.repeat_nudge_after_id = None
        self.repeat_nudge_delta = None

    def _publish_scaled_nudge(self, dx_scale: float, dy_scale: float, yaw_scale: float) -> None:
        dx, dy, yaw = self._scaled_delta(dx_scale, dy_scale, yaw_scale)
        self._publish_manual_pose_delta(dx, dy, yaw)

    def _publish_manual_pose_delta(self, dx: float, dy: float, yaw: float) -> None:
        if self.ros_node is None or self.manual_pose_publisher is None or TwistStamped is None:
            self.status_var.set("ROS 微调节点不可用")
            return

        msg = TwistStamped()
        msg.header.stamp = self.ros_node.get_clock().now().to_msg()
        msg.header.frame_id = BODY_DELTA_FRAME if self.adjust_frame_var.get() == "body" else ODOM_DELTA_FRAME
        msg.twist.linear.x = dx
        msg.twist.linear.y = dy
        msg.twist.linear.z = 0.0
        msg.twist.angular.z = yaw
        self.manual_pose_publisher.publish(msg)

        frame_name = "车体系" if self.adjust_frame_var.get() == "body" else "地图系"
        self.status_var.set(
            f"已发送微调 {frame_name}: dx={dx:.3f} dy={dy:.3f} yaw={math.degrees(yaw):.2f}deg"
        )

    def _on_key_press(self, event: tk.Event) -> None:
        if not self.keyboard_adjust_var.get():
            return
        focus_widget = self.root.focus_get()
        if isinstance(focus_widget, (tk.Entry, ttk.Entry, ttk.Combobox, tk.Text, ScrolledText)):
            return

        key = event.keysym.lower()
        key_to_delta = {
            "w": (1.0, 0.0, 0.0),
            "s": (-1.0, 0.0, 0.0),
            "a": (0.0, 1.0, 0.0),
            "d": (0.0, -1.0, 0.0),
            "q": (0.0, 0.0, 1.0),
            "e": (0.0, 0.0, -1.0),
        }
        if key in key_to_delta:
            self._publish_scaled_nudge(*key_to_delta[key])

    def _validate_inputs(self, for_passion_1: bool) -> bool:
        world = self.world_var.get().strip()
        params = Path(self.params_var.get().strip())
        prior_pcd = self.prior_pcd_var.get().strip()

        if not world:
            messagebox.showerror("参数错误", "地图名不能为空。")
            return False
        if not params.is_file():
            messagebox.showerror("参数错误", f"参数文件不存在:\n{params}")
            return False
        if for_passion_1 and prior_pcd and not Path(prior_pcd).is_file():
            messagebox.showerror("参数错误", f"先验 PCD 不存在:\n{prior_pcd}")
            return False
        return True

    def _initial_pose_values(self) -> tuple[str, str, str] | None:
        try:
            x = float(self.initial_x_var.get().strip())
            y = float(self.initial_y_var.get().strip())
            yaw_deg = float(self.initial_yaw_deg_var.get().strip())
        except ValueError:
            messagebox.showerror("参数错误", "P3 初始位姿需要填写数字: x / y / yaw deg。")
            return None

        return f"{x:.6f}", f"{y:.6f}", f"{math.radians(yaw_deg):.9f}"

    def _selected_decision_bt_xml(self) -> str:
        label = self.decision_bt_var.get().strip()
        for option_label, filename in DECISION_BT_OPTIONS:
            if option_label == label:
                return filename
        return DECISION_BT_OPTIONS[0][1]

    def _build_env(self, for_passion_2: bool) -> dict[str, str]:
        env = os.environ.copy()
        env["PASSION_FORCE_SOFTWARE_GL"] = "1" if self.software_gl_var.get() else "0"
        env["PASSION_SMALL_POINT_LIO_AUTO_RELOCALIZATION"] = "True" if self.auto_relocalization_var.get() else "False"
        env["PASSION_START_DECISION_STACK"] = "True" if self.start_decision_var.get() else "False"
        env["PASSION_BT_XML"] = self._selected_decision_bt_xml()
        env["PASSION_PARAMS_FILE"] = self.params_var.get().strip()
        if for_passion_2:
            env["PASSION_ROS_LOCALHOST_ONLY"] = "1" if self.localhost_only_var.get() else "0"
        return env

    def _terminate_process_group(
        self,
        process: subprocess.Popen[str],
        mode: str,
        timeout_sec: float,
    ) -> bool:
        if process.poll() is not None:
            return True

        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            return True

        try:
            process.wait(timeout=timeout_sec)
            self._enqueue(f"[launcher] {mode} 已停止。")
            return True
        except subprocess.TimeoutExpired:
            self._enqueue(f"[launcher] {mode} 停止超时，强制结束进程组。")

        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            return True

        try:
            process.wait(timeout=3.0)
            return True
        except subprocess.TimeoutExpired:
            self._enqueue(f"[launcher] warn: {mode} 进程组仍未完全退出。")
            return False

    def _start_command(self, mode: str, command: list[str], env: dict[str, str]) -> None:
        old_process = self.process
        old_mode = self.process_mode
        if old_process and old_process.poll() is None:
            self._enqueue("[launcher] 发现已有启动链在运行，等待旧进程组退出后再启动新链路。")
            self.status_var.set(f"正在切换: 停止 {old_mode} ...")
            self._terminate_process_group(old_process, old_mode, STARTUP_SWITCH_TIMEOUT_SEC)
            if self.process is old_process:
                self.process = None

        self.process_mode = mode
        self.status_var.set(f"{mode} 启动中...")
        self._enqueue(f"\n[launcher] 启动 {mode}")
        self._enqueue(f"[launcher] 命令: {shlex.join(command)}")
        if env.get("PASSION_PARAMS_FILE"):
            self._enqueue(f"[launcher] 导航参数: {env.get('PASSION_PARAMS_FILE', '')}")
        if mode in ("Passion 1", "Passion 3") and env.get("PASSION_START_DECISION_STACK") == "True":
            self._enqueue(f"[launcher] 上场行为树: {env.get('PASSION_BT_XML', '')}")

        process = subprocess.Popen(
            command,
            cwd=str(WORKSPACE_DIR),
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
        self.process = process
        threading.Thread(target=self._read_process_output, args=(process,), daemon=True).start()
        threading.Thread(target=self._wait_for_process_exit, args=(process, mode), daemon=True).start()

    def _run_aux_command(self, mode: str, script: str) -> None:
        self.status_var.set(f"{mode} 执行中...")
        cleaned_script = textwrap.dedent(script).strip()
        command = ["bash", "-lc", cleaned_script]
        self._enqueue(f"\n[launcher] 执行 {mode}")
        self._enqueue(f"[launcher] 命令: bash -lc {shlex.quote(cleaned_script)}")

        def worker() -> None:
            process = subprocess.Popen(
                command,
                cwd=str(WORKSPACE_DIR),
                env=os.environ.copy(),
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True,
            )
            if process.stdout is not None:
                for line in process.stdout:
                    self._enqueue(line)
            return_code = process.wait()
            self._enqueue(f"[launcher] {mode} 完成，返回码: {return_code}")
            self.root.after(0, lambda: self.status_var.set(f"{mode} 完成 ({return_code})"))

        threading.Thread(target=worker, daemon=True).start()

    def _read_process_output(self, process: subprocess.Popen[str]) -> None:
        if process.stdout is None:
            return
        for line in process.stdout:
            self._enqueue(line)

    def _wait_for_process_exit(self, process: subprocess.Popen[str], mode: str) -> None:
        return_code = process.wait()
        self._enqueue(f"[launcher] {mode} 已退出，返回码: {return_code}")
        if self.process is process:
            self.process = None
            self.root.after(0, lambda: self.status_var.set(f"{mode} 已退出 ({return_code})"))

    def start_passion_1(self) -> None:
        if not self._validate_inputs(for_passion_1=True):
            return

        command = [
            "bash",
            str(START_PASSION_1),
            self.world_var.get().strip(),
            self.params_var.get().strip(),
        ]
        prior_pcd = self.prior_pcd_var.get().strip()
        if prior_pcd:
            command.append(prior_pcd)

        self._start_command("Passion 1", command, self._build_env(for_passion_2=False))

    def start_passion_2(self) -> None:
        if not self._validate_inputs(for_passion_1=False):
            return

        command = [
            "bash",
            str(START_PASSION_2),
            self.world_var.get().strip(),
            self.params_var.get().strip(),
        ]
        self._start_command("Passion 2", command, self._build_env(for_passion_2=True))

    def start_bag_mapping(self) -> None:
        if not self._validate_inputs(for_passion_1=False):
            return

        command = [
            "bash",
            str(START_PASSION_2),
            self.world_var.get().strip(),
            self.params_var.get().strip(),
        ]
        env = self._build_env(for_passion_2=True)
        env["PASSION_USE_LIVOX_DRIVER"] = "0"
        env["PASSION_USE_SIM_TIME"] = "True"
        env["PASSION_RVIZ_CONFIG"] = str(BRINGUP_DIR / "rviz/mapping_safe_view.rviz")
        self._start_command("录包建图", command, env)

    def start_passion_3(self) -> None:
        if not self._validate_inputs(for_passion_1=False):
            return

        initial_pose = self._initial_pose_values()
        if initial_pose is None:
            return

        initial_x, initial_y, initial_yaw = initial_pose
        command = [
            "bash",
            str(START_PASSION_3),
            self.world_var.get().strip(),
            self.params_var.get().strip(),
            initial_x,
            initial_y,
            initial_yaw,
        ]
        env = self._build_env(for_passion_2=False)
        env["PASSION_SMALL_POINT_LIO_AUTO_RELOCALIZATION"] = "False"
        env["PASSION_USE_SMALL_GICP_RELOCALIZATION"] = "False"
        self._start_command("Passion 3", command, env)

    def save_grid_map(self) -> None:
        world = self.world_var.get().strip()
        if not world:
            messagebox.showerror("参数错误", "地图名不能为空。")
            return

        self._run_aux_command(
            "保存栅格地图",
            f"""
            {ROS_SETUP}
            mkdir -p {shlex.quote(str(MAP_EXPORT_DIR))}
            ros2 run nav2_map_server map_saver_cli -f {shlex.quote(str(MAP_EXPORT_DIR / world))} --ros-args -r __ns:=/{NAMESPACE}
            echo "[map] 已请求保存栅格地图，当前文件:"
            ls -lh {shlex.quote(str(MAP_EXPORT_DIR))}/{shlex.quote(world)}*.yaml {shlex.quote(str(MAP_EXPORT_DIR))}/{shlex.quote(world)}*.pgm 2>/dev/null || true
            """,
        )

    def save_pointcloud_map(self) -> None:
        world = self.world_var.get().strip()
        if not world:
            messagebox.showerror("参数错误", "地图名不能为空。")
            return

        self._run_aux_command(
            "保存点云地图",
            f"""
            {ROS_SETUP}
            set -e
            if ! timeout 5s ros2 service type /{NAMESPACE}/map_save >/dev/null 2>&1; then
              echo "[pcd] /{NAMESPACE}/map_save 不存在，点云保存服务没有启动。"
              echo "[pcd] 当前 small_point_lio 节点:"
              ros2 node list | grep '/{NAMESPACE}/small_point_lio' || true
              echo "[pcd] 最近 small_point_lio 崩溃日志:"
              grep -R "small_point_lio_node.*process has died" /home/nuc/.ros/log/*/launch.log 2>/dev/null | tail -5 || true
              exit 1
            fi
            timeout 120s ros2 service call /{NAMESPACE}/map_save std_srvs/srv/Trigger
            if [[ ! -s {shlex.quote(str(SMALL_POINT_LIO_PCD))} ]]; then
              echo "[pcd] 没有生成有效点云: {SMALL_POINT_LIO_PCD}" >&2
              exit 1
            fi
            mkdir -p {shlex.quote(str(DEFAULT_PCD_DIR))}
            cp -f {shlex.quote(str(SMALL_POINT_LIO_PCD))} {shlex.quote(str(DEFAULT_PCD_DIR / f"{world}.pcd"))}
            echo "[pcd] 已保存点云:"
            ls -lh {shlex.quote(str(SMALL_POINT_LIO_PCD))} {shlex.quote(str(DEFAULT_PCD_DIR / f"{world}.pcd"))}
            """,
        )

    def start_rosbag_recording(self) -> None:
        if self.rosbag_process and self.rosbag_process.poll() is None:
            messagebox.showinfo("正在录包", f"当前 rosbag 仍在录制:\n{self.rosbag_path}")
            return

        world = self.world_var.get().strip() or DEFAULT_WORLD
        safe_world = "".join(ch if ch.isalnum() or ch in ("-", "_") else "_" for ch in world)
        self.rosbag_path = ROSBAG_DIR / f"{safe_world}_mapping_{subprocess.check_output(['date', '+%Y%m%d_%H%M%S'], text=True).strip()}"
        record_topics = (*ROSBAG_REQUIRED_TOPICS, *ROSBAG_OPTIONAL_TOPICS)
        record_topic_args = " ".join(shlex.quote(topic) for topic in record_topics)
        required_topic_args = " ".join(shlex.quote(topic) for topic in ROSBAG_REQUIRED_TOPICS)
        optional_topic_args = " ".join(shlex.quote(topic) for topic in ROSBAG_OPTIONAL_TOPICS)
        qos_override_path = self.rosbag_path.parent / ".rosbag_qos_overrides.yaml"

        script = f"""
        {ROS_SETUP}
        mkdir -p {shlex.quote(str(ROSBAG_DIR))}
        record_topics=({record_topic_args})
        required_topics=({required_topic_args})
        optional_topics=({optional_topic_args})
        qos_override={shlex.quote(str(qos_override_path))}

        cat > "$qos_override" <<'YAML'
/{NAMESPACE}/tf_static:
  history: keep_last
  depth: 100
  reliability: reliable
  durability: transient_local
YAML

        echo "[rosbag] 计划录制话题:"
        printf '[rosbag]   %s\\n' "${{record_topics[@]}}"

        topic_list="$(timeout 5s ros2 topic list --no-daemon 2>/tmp/passion_rosbag_topic_list.err || true)"
        if [[ -z "$topic_list" ]]; then
          echo "[rosbag] warn: 当前无法读取 ROS topic 列表，录包会继续启动并等待话题。"
          cat /tmp/passion_rosbag_topic_list.err 2>/dev/null || true
        else
          missing_required=0
          for topic in "${{required_topics[@]}}"; do
            if ! grep -Fxq "$topic" <<<"$topic_list"; then
              echo "[rosbag] warn: 当前没看到必录话题: $topic"
              missing_required=1
            fi
          done
          for topic in "${{optional_topics[@]}}"; do
            if ! grep -Fxq "$topic" <<<"$topic_list"; then
              echo "[rosbag] info: 当前没看到可选时间话题: $topic"
            fi
          done
          if [[ "$missing_required" == "1" ]]; then
            echo "[rosbag] 请确认已先启动 Passion 2；rosbag 会继续等待后续发布的话题。"
          fi
        fi

        ros2 bag record \\
          --qos-profile-overrides-path "$qos_override" \\
          -o {shlex.quote(str(self.rosbag_path))} \\
          "${{record_topics[@]}}"
        """
        cleaned_script = textwrap.dedent(script).strip()
        command = ["bash", "-lc", cleaned_script]

        self.status_var.set("rosbag 录制中...")
        self._enqueue("\n[rosbag] 开始录制建图 rosbag")
        self._enqueue(f"[rosbag] 保存目录: {self.rosbag_path}")
        self._enqueue(f"[rosbag] 命令: bash -lc {shlex.quote(cleaned_script)}")

        self.rosbag_process = subprocess.Popen(
            command,
            cwd=str(WORKSPACE_DIR),
            env=os.environ.copy(),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
        threading.Thread(target=self._read_rosbag_output, daemon=True).start()
        threading.Thread(target=self._wait_for_rosbag_exit, daemon=True).start()

    def _read_rosbag_output(self) -> None:
        process = self.rosbag_process
        if process is None or process.stdout is None:
            return
        for line in process.stdout:
            self._enqueue(line)

    def _wait_for_rosbag_exit(self) -> None:
        process = self.rosbag_process
        if process is None:
            return
        return_code = process.wait()
        self._enqueue(f"[rosbag] 录制已退出，返回码: {return_code}")
        if self.rosbag_path is not None:
            self._enqueue(f"[rosbag] 文件目录: {self.rosbag_path}")
        self.root.after(0, lambda: self.status_var.set(f"rosbag 录制已退出 ({return_code})"))

    def stop_rosbag_recording(self) -> None:
        process = self.rosbag_process
        if process is None or process.poll() is not None:
            self._enqueue("[rosbag] 当前没有运行中的 rosbag 录制。")
            self.status_var.set("当前没有录包")
            return

        self._enqueue("[rosbag] 停止录制...")
        self.status_var.set("rosbag 停止中...")
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            return

        def force_stop() -> None:
            if process.poll() is None:
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                    self._enqueue("[rosbag] 已请求强制停止。")
                except ProcessLookupError:
                    pass

        self.root.after(3000, force_stop)

    def _find_latest_rosbag(self) -> Path | None:
        if not ROSBAG_DIR.is_dir():
            return None

        candidates = [path for path in ROSBAG_DIR.iterdir() if self._rosbag_message_count(path) > 0]
        if not candidates:
            return None

        world = self.world_var.get().strip()
        if world:
            safe_world = "".join(ch if ch.isalnum() or ch in ("-", "_") else "_" for ch in world)
            world_candidates = [path for path in candidates if path.name.startswith(f"{safe_world}_")]
            if world_candidates:
                candidates = world_candidates

        return max(candidates, key=lambda path: (path / "metadata.yaml").stat().st_mtime)

    def _selected_or_latest_rosbag(self) -> Path | None:
        if self.rosbag_play_path is not None and self._rosbag_message_count(self.rosbag_play_path) > 0:
            return self.rosbag_play_path
        return self._find_latest_rosbag()

    def _rosbag_message_count(self, bag_path: Path) -> int:
        metadata_path = bag_path / "metadata.yaml"
        if not metadata_path.is_file():
            return 0

        try:
            for line in metadata_path.read_text(encoding="utf-8", errors="replace").splitlines():
                if line.startswith("  message_count:"):
                    return int(line.split(":", 1)[1].strip())
        except (OSError, ValueError):
            return 0
        return 0

    def start_rosbag_playback(self) -> None:
        if self.rosbag_play_process and self.rosbag_play_process.poll() is None:
            messagebox.showinfo("正在播放", f"当前 rosbag 仍在播放:\n{self.rosbag_play_path}")
            return

        bag_path = self._selected_or_latest_rosbag()
        if bag_path is None:
            messagebox.showerror("找不到录包", f"没有找到可播放的 ROS 2 bag:\n{ROSBAG_DIR}")
            return

        if self.process_mode != "录包建图":
            self._enqueue("[rosbag play] warn: 当前启动链不是“录包建图”。回放建图请先点“录包建图启动”，否则 TF 时间可能不一致。")

        self.rosbag_play_path = bag_path
        self.rosbag_play_paused = False
        play_topic_args = " ".join(shlex.quote(topic) for topic in ROSBAG_PLAYBACK_TOPICS)
        script = f"""
        {ROS_SETUP}
        ros2 bag play --disable-keyboard-controls --clock 100 {shlex.quote(str(bag_path))} --topics {play_topic_args}
        """
        cleaned_script = textwrap.dedent(script).strip()

        self.status_var.set("rosbag 播放中...")
        self._enqueue(f"\n[rosbag play] 开始播放: {bag_path}")
        self._enqueue("[rosbag play] 模拟建图只播放 Livox 点云/IMU，不回放录包 TF，避免和当前建图 TF 冲突。")
        self._enqueue("[rosbag play] 已启用 --clock 100；录包建图启动会使用 use_sim_time=True。")
        self._enqueue("[rosbag play] 播放话题:")
        for topic in ROSBAG_PLAYBACK_TOPICS:
            self._enqueue(f"[rosbag play]   {topic}")
        self._enqueue(f"[rosbag play] 命令: bash -lc {shlex.quote(cleaned_script)}")
        self.rosbag_play_process = subprocess.Popen(
            ["bash", "-lc", cleaned_script],
            cwd=str(WORKSPACE_DIR),
            env=os.environ.copy(),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
        threading.Thread(target=self._read_rosbag_play_output, daemon=True).start()
        threading.Thread(target=self._wait_for_rosbag_play_exit, daemon=True).start()

    def _read_rosbag_play_output(self) -> None:
        process = self.rosbag_play_process
        if process is None or process.stdout is None:
            return
        for line in process.stdout:
            self._enqueue(line)

    def _wait_for_rosbag_play_exit(self) -> None:
        process = self.rosbag_play_process
        if process is None:
            return
        return_code = process.wait()
        self.rosbag_play_paused = False
        self._enqueue(f"[rosbag play] 播放已退出，返回码: {return_code}")
        self.root.after(0, lambda: self.status_var.set(f"rosbag 播放已退出 ({return_code})"))

    def pause_rosbag_playback(self) -> None:
        process = self.rosbag_play_process
        if process is None or process.poll() is not None:
            self._enqueue("[rosbag play] 当前没有运行中的 rosbag 播放。")
            self.status_var.set("当前没有播放录包")
            return
        if self.rosbag_play_paused:
            self._enqueue("[rosbag play] rosbag 已经是暂停状态。")
            return

        try:
            os.killpg(process.pid, signal.SIGSTOP)
        except ProcessLookupError:
            return
        self.rosbag_play_paused = True
        self.status_var.set("rosbag 播放已暂停")
        self._enqueue("[rosbag play] 已暂停播放。")

    def resume_rosbag_playback(self) -> None:
        process = self.rosbag_play_process
        if process is None or process.poll() is not None:
            self._enqueue("[rosbag play] 当前没有运行中的 rosbag 播放。")
            self.status_var.set("当前没有播放录包")
            return
        if not self.rosbag_play_paused:
            self._enqueue("[rosbag play] rosbag 当前没有暂停。")
            return

        try:
            os.killpg(process.pid, signal.SIGCONT)
        except ProcessLookupError:
            return
        self.rosbag_play_paused = False
        self.status_var.set("rosbag 播放中...")
        self._enqueue("[rosbag play] 已继续播放。")

    def stop_rosbag_playback(self) -> None:
        process = self.rosbag_play_process
        if process is None or process.poll() is not None:
            self._enqueue("[rosbag play] 当前没有运行中的 rosbag 播放。")
            self.status_var.set("当前没有播放录包")
            return

        self._enqueue("[rosbag play] 停止播放...")
        self.status_var.set("rosbag 播放停止中...")
        try:
            os.killpg(process.pid, signal.SIGCONT)
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            return
        self.rosbag_play_paused = False

        def force_stop() -> None:
            if process.poll() is None:
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                    self._enqueue("[rosbag play] 已请求强制停止。")
                except ProcessLookupError:
                    pass

        self.root.after(2000, force_stop)

    def install_default_maps(self) -> None:
        world = self.world_var.get().strip()
        if not world:
            messagebox.showerror("参数错误", "地图名不能为空。")
            return

        self._run_aux_command(
            "安装默认地图",
            f"""
            set -e
            map_src=""
            if [[ -f {shlex.quote(str(MAP_EXPORT_DIR / f"{world}.yaml"))} ]]; then
              map_src={shlex.quote(str(MAP_EXPORT_DIR / f"{world}.yaml"))}
            else
              map_src="$(ls -t {shlex.quote(str(MAP_EXPORT_DIR))}/{shlex.quote(world)}*.yaml 2>/dev/null | head -n 1 || true)"
            fi
            if [[ -z "$map_src" || ! -f "$map_src" ]]; then
              echo "[install] 找不到栅格 yaml: {MAP_EXPORT_DIR}/{world}*.yaml" >&2
              exit 1
            fi

            image_name="$(awk -F': *' '/^image:/ {{print $2; exit}}' "$map_src" | tr -d '"')"
            if [[ -z "$image_name" ]]; then
              echo "[install] yaml 内没有 image 字段: $map_src" >&2
              exit 1
            fi
            if [[ "$image_name" = /* ]]; then
              pgm_src="$image_name"
            else
              pgm_src="$(dirname "$map_src")/$image_name"
            fi
            if [[ ! -f "$pgm_src" ]]; then
              echo "[install] 找不到栅格 pgm: $pgm_src" >&2
              exit 1
            fi
            if [[ ! -f {shlex.quote(str(SMALL_POINT_LIO_PCD))} ]]; then
              echo "[install] 找不到点云 pcd: {SMALL_POINT_LIO_PCD}" >&2
              exit 1
            fi

            mkdir -p {shlex.quote(str(DEFAULT_MAP_DIR))} {shlex.quote(str(DEFAULT_PCD_DIR))}
            cp "$map_src" {shlex.quote(str(DEFAULT_MAP_DIR / f"{world}.yaml"))}
            cp "$pgm_src" {shlex.quote(str(DEFAULT_MAP_DIR / f"{world}.pgm"))}
            cp {shlex.quote(str(SMALL_POINT_LIO_PCD))} {shlex.quote(str(DEFAULT_PCD_DIR / f"{world}.pcd"))}
            perl -0pi -e 's/^image:\\s*.*/image: {world}.pgm/m' {shlex.quote(str(DEFAULT_MAP_DIR / f"{world}.yaml"))}

            echo "[install] 已安装默认地图:"
            ls -lh {shlex.quote(str(DEFAULT_MAP_DIR / f"{world}.yaml"))} {shlex.quote(str(DEFAULT_MAP_DIR / f"{world}.pgm"))} {shlex.quote(str(DEFAULT_PCD_DIR / f"{world}.pcd"))}
            """,
        )

    def check_navigation(self) -> None:
        self._run_aux_command(
            "检查导航链路",
            f"""
            {ROS_SETUP}
            echo "[check] action:"
            ros2 action list | grep {NAMESPACE} || true
            echo
            echo "[check] /{NAMESPACE}/map:"
            ros2 topic info /{NAMESPACE}/map -v || true
            """,
        )

    def stop_current(self) -> None:
        process = self.process
        if process is None or process.poll() is not None:
            self.status_var.set("当前没有运行中的启动链")
            self._enqueue("[launcher] 当前没有运行中的启动链。")
            return

        self._enqueue(f"[launcher] 停止 {self.process_mode} ...")
        self.status_var.set(f"{self.process_mode} 停止中...")
        mode = self.process_mode

        def worker() -> None:
            self._terminate_process_group(process, mode, STOP_TIMEOUT_SEC)
            if self.process is process:
                self.process = None
            self.root.after(0, lambda: self.status_var.set(f"{mode} 已停止"))

        threading.Thread(target=worker, daemon=True).start()

    def _on_close(self) -> None:
        self._stop_repeating_nudge()
        if self.rosbag_process and self.rosbag_process.poll() is None:
            self.stop_rosbag_recording()
        if self.rosbag_play_process and self.rosbag_play_process.poll() is None:
            self.stop_rosbag_playback()
        if self.process and self.process.poll() is None:
            should_close = messagebox.askyesno("退出确认", "当前仍有启动链在运行，退出前停止它吗？")
            if not should_close:
                return
            self.stop_current()
        self._shutdown_ros()
        self.root.after(300, self.root.destroy)

    def _handle_process_signal(self, _signum, _frame) -> None:
        self.root.after(0, self._force_close)

    def _force_close(self) -> None:
        self._stop_repeating_nudge()
        self._shutdown_ros()
        self.root.destroy()

    def _shutdown_ros(self) -> None:
        if self.ros_node is not None:
            self.ros_node.destroy_node()
            self.ros_node = None
        if rclpy is not None and rclpy.ok():
            rclpy.shutdown()


def main() -> None:
    root = tk.Tk()
    app = PassionLauncherApp(root)
    del app
    root.mainloop()


if __name__ == "__main__":
    main()
