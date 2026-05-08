#!/usr/bin/env python3
"""Desktop launcher for the Passion navigation startup scripts."""

from __future__ import annotations

import os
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


WORKSPACE_DIR = Path("/home/nuc/rm_2026")
BRINGUP_DIR = WORKSPACE_DIR / "src/navigation/pb2025_sentry_nav/pb2025_nav_bringup"
START_PASSION_1 = Path("/home/nuc/start_passion_1")
START_PASSION_2 = Path("/home/nuc/start_passion_2")
DEFAULT_WORLD = "scans"
DEFAULT_PARAMS = BRINGUP_DIR / "config/reality/nav2_params_mppi_cod_style.yaml"
MAP_EXPORT_DIR = Path("/home/nuc/maps")
ROSBAG_DIR = Path("/home/nuc/rosbags")
DEFAULT_MAP_DIR = BRINGUP_DIR / "map/reality"
DEFAULT_PCD_DIR = BRINGUP_DIR / "pcd/reality"
SMALL_POINT_LIO_PCD = WORKSPACE_DIR / "src/navigation/pb2025_sentry_nav/small_point_lio/pcd/scan.pcd"
NAMESPACE = "red_standard_robot1"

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
        self.root.geometry("980x760")

        self.process: subprocess.Popen[str] | None = None
        self.process_mode = ""
        self.rosbag_process: subprocess.Popen[str] | None = None
        self.rosbag_path: Path | None = None
        self.log_queue: queue.Queue[str] = queue.Queue()

        self.world_var = tk.StringVar(value=DEFAULT_WORLD)
        self.params_var = tk.StringVar(value=str(DEFAULT_PARAMS))
        self.prior_pcd_var = tk.StringVar(value="")
        self.software_gl_var = tk.BooleanVar(value=False)
        self.start_decision_var = tk.BooleanVar(value=True)
        self.localhost_only_var = tk.BooleanVar(value=False)
        self.status_var = tk.StringVar(value="就绪")

        self._build_ui()
        self._drain_log_queue()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self) -> None:
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(1, weight=1)

        top = ttk.Frame(self.root, padding=12)
        top.grid(row=0, column=0, sticky="nsew")
        top.columnconfigure(1, weight=1)

        ttk.Label(top, text="地图名").grid(row=0, column=0, sticky="w", pady=4)
        ttk.Entry(top, textvariable=self.world_var).grid(row=0, column=1, sticky="ew", pady=4)

        ttk.Label(top, text="参数 YAML").grid(row=1, column=0, sticky="w", pady=4)
        ttk.Entry(top, textvariable=self.params_var).grid(row=1, column=1, sticky="ew", pady=4)
        ttk.Button(top, text="浏览", command=self._browse_params).grid(row=1, column=2, padx=(8, 0), pady=4)

        ttk.Label(top, text="先验 PCD").grid(row=2, column=0, sticky="w", pady=4)
        ttk.Entry(top, textvariable=self.prior_pcd_var).grid(row=2, column=1, sticky="ew", pady=4)
        ttk.Button(top, text="浏览", command=self._browse_pcd).grid(row=2, column=2, padx=(8, 0), pady=4)

        options = ttk.Frame(top)
        options.grid(row=3, column=0, columnspan=3, sticky="w", pady=(8, 6))
        ttk.Checkbutton(options, text="软件渲染 GL", variable=self.software_gl_var).grid(row=0, column=0, padx=(0, 16))
        ttk.Checkbutton(options, text="P1 启动决策栈", variable=self.start_decision_var).grid(row=0, column=1, padx=(0, 16))
        ttk.Checkbutton(options, text="P2 仅本机 ROS", variable=self.localhost_only_var).grid(row=0, column=2)

        hints = ttk.Label(
            top,
            text=(
                "完整流程: 1 启动 Passion 2 -> 2 开始录包 -> 3 保存栅格 -> 4 保存点云 -> 5 安装默认地图 -> 6 停止当前 -> 7 启动 Passion 1 -> 8 检查链路\n"
                "栅格会保存到 /home/nuc/maps；安装时会复制为 pb2025_nav_bringup/map/reality/<地图名>.yaml/.pgm。\n"
                "点云会从 small_point_lio/pcd/scan.pcd 复制为 pb2025_nav_bringup/pcd/reality/<地图名>.pcd；rosbag 会保存到 /home/nuc/rosbags。"
            ),
            justify="left",
        )
        hints.grid(row=4, column=0, columnspan=3, sticky="w", pady=(4, 8))

        buttons = ttk.Frame(top)
        buttons.grid(row=5, column=0, columnspan=3, sticky="w")
        ttk.Button(buttons, text="1 启动 Passion 2", command=self.start_passion_2).grid(row=0, column=0, padx=(0, 8), pady=(0, 6))
        ttk.Button(buttons, text="2 开始录包", command=self.start_rosbag_recording).grid(row=0, column=1, padx=(0, 8), pady=(0, 6))
        ttk.Button(buttons, text="停止录包", command=self.stop_rosbag_recording).grid(row=0, column=2, padx=(0, 8), pady=(0, 6))
        ttk.Button(buttons, text="3 保存栅格", command=self.save_grid_map).grid(row=0, column=3, padx=(0, 8), pady=(0, 6))
        ttk.Button(buttons, text="4 保存点云", command=self.save_pointcloud_map).grid(row=0, column=4, padx=(0, 8), pady=(0, 6))
        ttk.Button(buttons, text="5 安装默认地图", command=self.install_default_maps).grid(row=1, column=0, padx=(0, 8))
        ttk.Button(buttons, text="6 停止当前", command=self.stop_current).grid(row=1, column=1, padx=(0, 8))
        ttk.Button(buttons, text="7 启动 Passion 1", command=self.start_passion_1).grid(row=1, column=2, padx=(0, 8))
        ttk.Button(buttons, text="8 检查链路", command=self.check_navigation).grid(row=1, column=3, padx=(0, 8))
        ttk.Button(buttons, text="清空日志", command=self.clear_log).grid(row=1, column=4, padx=(0, 8))

        ttk.Label(top, textvariable=self.status_var).grid(row=6, column=0, columnspan=3, sticky="w", pady=(8, 0))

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

    def _browse_pcd(self) -> None:
        path = filedialog.askopenfilename(
            title="选择先验 PCD",
            initialdir=str((BRINGUP_DIR / "pcd/reality")),
            filetypes=[("PCD", "*.pcd"), ("All files", "*")],
        )
        if path:
            self.prior_pcd_var.set(path)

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

    def _build_env(self, for_passion_2: bool) -> dict[str, str]:
        env = os.environ.copy()
        env["PASSION_FORCE_SOFTWARE_GL"] = "1" if self.software_gl_var.get() else "0"
        env["PASSION_START_DECISION_STACK"] = "True" if self.start_decision_var.get() else "False"
        if for_passion_2:
            env["PASSION_ROS_LOCALHOST_ONLY"] = "1" if self.localhost_only_var.get() else "0"
        return env

    def _start_command(self, mode: str, command: list[str], env: dict[str, str]) -> None:
        if self.process and self.process.poll() is None:
            self._enqueue("[launcher] 发现已有启动链在运行，先停止当前进程组。")
            self.stop_current()

        self.process_mode = mode
        self.status_var.set(f"{mode} 启动中...")
        self._enqueue(f"\n[launcher] 启动 {mode}")
        self._enqueue(f"[launcher] 命令: {shlex.join(command)}")

        self.process = subprocess.Popen(
            command,
            cwd=str(WORKSPACE_DIR),
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
        threading.Thread(target=self._read_process_output, daemon=True).start()
        threading.Thread(target=self._wait_for_process_exit, daemon=True).start()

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

    def _read_process_output(self) -> None:
        assert self.process is not None
        if self.process.stdout is None:
            return
        for line in self.process.stdout:
            self._enqueue(line)

    def _wait_for_process_exit(self) -> None:
        assert self.process is not None
        return_code = self.process.wait()
        self._enqueue(f"[launcher] {self.process_mode} 已退出，返回码: {return_code}")
        self.root.after(0, lambda: self.status_var.set(f"{self.process_mode} 已退出 ({return_code})"))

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
        self._run_aux_command(
            "保存点云地图",
            f"""
            {ROS_SETUP}
            ros2 service call /{NAMESPACE}/map_save std_srvs/srv/Trigger
            echo "[pcd] 默认点云路径:"
            ls -lh {shlex.quote(str(SMALL_POINT_LIO_PCD))} 2>/dev/null || true
            """,
        )

    def start_rosbag_recording(self) -> None:
        if self.rosbag_process and self.rosbag_process.poll() is None:
            messagebox.showinfo("正在录包", f"当前 rosbag 仍在录制:\n{self.rosbag_path}")
            return

        world = self.world_var.get().strip() or DEFAULT_WORLD
        safe_world = "".join(ch if ch.isalnum() or ch in ("-", "_") else "_" for ch in world)
        self.rosbag_path = ROSBAG_DIR / f"{safe_world}_mapping_{subprocess.check_output(['date', '+%Y%m%d_%H%M%S'], text=True).strip()}"

        script = f"""
        {ROS_SETUP}
        mkdir -p {shlex.quote(str(ROSBAG_DIR))}
        ros2 bag record -o {shlex.quote(str(self.rosbag_path))} \\
          /livox/lidar \\
          /livox/imu \\
          /tf \\
          /tf_static \\
          /{NAMESPACE}/joint_states \\
          /{NAMESPACE}/aft_mapped_to_init \\
          /{NAMESPACE}/cloud_registered \\
          /{NAMESPACE}/terrain_map \\
          /{NAMESPACE}/terrain_map_ext \\
          /{NAMESPACE}/obstacle_scan \\
          /{NAMESPACE}/map \\
          /{NAMESPACE}/map_metadata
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

        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            return

        def force_stop() -> None:
            if process.poll() is None:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                    self._enqueue(f"[launcher] 已强制结束 {self.process_mode}。")
                except ProcessLookupError:
                    pass

        self.root.after(2000, force_stop)

    def _on_close(self) -> None:
        if self.rosbag_process and self.rosbag_process.poll() is None:
            self.stop_rosbag_recording()
        if self.process and self.process.poll() is None:
            should_close = messagebox.askyesno("退出确认", "当前仍有启动链在运行，退出前停止它吗？")
            if not should_close:
                return
            self.stop_current()
        self.root.after(300, self.root.destroy)


def main() -> None:
    root = tk.Tk()
    app = PassionLauncherApp(root)
    del app
    root.mainloop()


if __name__ == "__main__":
    main()
