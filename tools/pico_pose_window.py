#!/usr/bin/env python3
"""Graphical, read-only PICO tracker and Tianji target-pose monitor."""

from __future__ import annotations

import socket
import sys
import time
from collections import deque

import numpy as np
import tkinter as tk
from tkinter import ttk
from scipy.spatial.transform import Rotation

from pico_pose_monitor import (
    PICO_CONFIG, ROLES, chest_pose_to_world, fmt_vec, load_controller,
    read_frame, rotation_delta_world, tracker_delta,
)
import yaml


COLORS = {"left": "#35b8e8", "right": "#f5a742"}


class PoseWindow:
    def __init__(self, root, sdk, serials, controller, robot_config):
        self.root = root
        self.sdk = sdk
        self.serials = serials
        self.controller = controller
        self.robot_config = robot_config
        self.serial_to_role = {serials[r]: r for r in ROLES}
        self.reference = None
        self.poses = {}
        self.output = {"wrist": {}, "arm": {}, "elbow": {}}
        self.last_frame = None
        self.last_fresh = None
        self.trails = {side: deque(maxlen=300) for side in ("left", "right")}

        root.title("PICO Tracker / Tianji Pose Monitor — READ ONLY")
        root.geometry("1450x900")
        root.minsize(1120, 720)
        root.configure(bg="#171b22")
        root.bind("<KeyPress-r>", self.reset_reference)
        root.bind("<KeyPress-R>", self.reset_reference)
        root.bind("<KeyPress-q>", lambda _event: root.destroy())
        root.bind("<Escape>", lambda _event: root.destroy())

        style = ttk.Style()
        style.theme_use("clam")
        style.configure("TFrame", background="#171b22")
        style.configure("TLabel", background="#171b22", foreground="#e6edf3")
        style.configure("Header.TLabel", font=("DejaVu Sans", 15, "bold"))
        style.configure("Info.TLabel", font=("DejaVu Sans Mono", 10))
        style.configure("Status.TLabel", font=("DejaVu Sans", 11, "bold"))

        header = ttk.Frame(root, padding=(14, 10))
        header.pack(fill="x")
        ttk.Label(header, text="PICO Tracker → Tianji Target Pose", style="Header.TLabel").pack(side="left")
        ttk.Label(header, text="READ ONLY ·  +X 前  /  +Y 左  /  +Z 上  ·  R 重新置零  ·  Q 退出").pack(side="right")
        self.status = ttk.Label(root, text="等待 tracker 数据…", style="Status.TLabel", padding=(14, 4))
        self.status.pack(fill="x")

        plot_row = ttk.Frame(root, padding=(10, 6))
        plot_row.pack(fill="both", expand=True)
        self.front = tk.Canvas(plot_row, bg="#202630", highlightthickness=0, height=400)
        self.side = tk.Canvas(plot_row, bg="#202630", highlightthickness=0, height=400)
        self.front.pack(side="left", fill="both", expand=True, padx=(0, 5))
        self.side.pack(side="left", fill="both", expand=True, padx=(5, 0))
        self.front.bind("<Configure>", lambda _e: self.redraw())
        self.side.bind("<Configure>", lambda _e: self.redraw())

        bottom = ttk.Frame(root, padding=(14, 8))
        bottom.pack(fill="x")
        self.info = ttk.Label(bottom, text="等待四个配置的 tracker…", style="Info.TLabel", justify="left")
        self.info.pack(anchor="w", fill="x")
        ttk.Label(root, text="圆点显示手腕 tracker 映射后的目标位移（相对初始 pose）；目标只计算，不发送给机械臂。",
                  padding=(14, 6), foreground="#aab4c0").pack(fill="x")
        self.root.after(30, self.update)

    def reset_reference(self, _event=None):
        if len(self.poses) != 4:
            self.status.configure(text="重置需要四个 tracker 都有有效数据。")
            return
        self.reference = {r: p.copy() for r, p in self.poses.items()}
        self.controller.reset()
        self.controller.initialize({f"pico_{r}": self.poses[r] for r in ROLES})
        for trail in self.trails.values():
            trail.clear()
        self.status.configure(text="已将当前 tracker 姿态重新记录为零点。")

    @staticmethod
    def _project(canvas, delta_cm, mode):
        width = max(canvas.winfo_width(), 300)
        height = max(canvas.winfo_height(), 260)
        left, right, top, bottom = 55, width - 28, 44, height - 42
        scale = min((right - left) / 100.0, (bottom - top) / 100.0)
        cx, cy = (left + right) / 2, (top + bottom) / 2
        if mode == "front":
            horizontal, hlabel = delta_cm[1], "Y 左 / 右 (cm)"
        else:
            horizontal, hlabel = delta_cm[0], "X 前 / 后 (cm)"
        x = cx + np.clip(horizontal, -50, 50) * scale
        y = cy - np.clip(delta_cm[2], -50, 50) * scale
        return width, height, left, right, top, bottom, cx, cy, scale, x, y, hlabel

    def draw_panel(self, canvas, mode, title):
        canvas.delete("all")
        w, h, left, right, top, bottom, cx, cy, scale, _, _, hlabel = self._project(
            canvas, np.zeros(3), mode
        )
        canvas.create_text(18, 14, text=title, fill="#f1f5f9", anchor="nw",
                           font=("DejaVu Sans", 13, "bold"))
        for cm in (-50, -25, 0, 25, 50):
            x = cx + cm * scale
            y = cy - cm * scale
            canvas.create_line(x, top, x, bottom, fill="#39424e", dash=(2, 4) if cm else ())
            canvas.create_line(left, y, right, y, fill="#39424e", dash=(2, 4) if cm else ())
            canvas.create_text(x, bottom + 14, text=str(cm), fill="#9aa6b2", font=("DejaVu Sans", 8))
            if cm:
                canvas.create_text(left - 20, y, text=str(cm), fill="#9aa6b2", font=("DejaVu Sans", 8))
        canvas.create_line(left, cy, right, cy, fill="#8a96a3", width=1.2)
        canvas.create_line(cx, top, cx, bottom, fill="#8a96a3", width=1.2)
        canvas.create_text((left + right) / 2, h - 12, text=hlabel, fill="#c7d0da")
        canvas.create_text(14, (top + bottom) / 2, text="Z 上 / 下 (cm)", fill="#c7d0da", angle=90)
        canvas.create_oval(cx - 5, cy - 5, cx + 5, cy + 5, outline="white", width=2)
        canvas.create_text(cx + 9, cy + 8, text="零点", fill="#e6edf3", anchor="nw", font=("DejaVu Sans", 8))

        for side in ("left", "right"):
            points = []
            for d in self.trails[side]:
                _, _, _, _, _, _, _, _, _, px, py, _ = self._project(canvas, d, mode)
                points.extend((px, py))
            color = COLORS[side]
            if len(points) >= 4:
                canvas.create_line(*points, fill=color, width=2, smooth=True)
            target = self._target_delta(side)
            if target is not None:
                _, _, _, _, _, _, _, _, _, px, py, _ = self._project(canvas, target, mode)
                canvas.create_oval(px - 7, py - 7, px + 7, py + 7,
                                   fill=color, outline="white", width=1.2)
                canvas.create_text(px + 10, py - 12, text=side, fill=color, anchor="w",
                                   font=("DejaVu Sans", 10, "bold"))

    def _target_delta(self, side):
        target = self.output["wrist"].get(side)
        if target is None:
            return None
        pos, quat = chest_pose_to_world(target[0], target[1], side, self.robot_config)
        init_pos, _ = chest_pose_to_world(
            self.robot_config.init_pos[side], self.robot_config.init_quat[side],
            side, self.robot_config,
        )
        return 100.0 * (pos - init_pos)

    def redraw(self):
        self.draw_panel(self.front, "front", "HAND TARGET · FRONT VIEW")
        self.draw_panel(self.side, "side", "HAND TARGET · SIDE VIEW")

    def _process_frame(self, current, frame):
        if not frame or frame == self.last_frame:
            return
        self.last_frame = frame
        self.last_fresh = time.monotonic()
        self.poses = current
        if len(current) == 4 and self.reference is None:
            self.reference = {r: p.copy() for r, p in current.items()}
            self.controller.initialize({f"pico_{r}": current[r] for r in ROLES})
        self.output = {"wrist": {}, "arm": {}, "elbow": {}}
        if self.reference is None:
            return
        for side in ("left", "right"):
            wr, ar = f"{side}_wrist", f"{side}_arm"
            if wr in current and wr in self.reference:
                self.output["wrist"][side] = self.controller.compute_target_pose(current[wr], f"pico_{wr}")
            if ar in current and ar in self.reference:
                self.output["arm"][side] = self.controller.compute_target_pose(current[ar], f"pico_{ar}")[0]
        for side in ("left", "right"):
            wrist = self.output["wrist"].get(side)
            arm = self.output["arm"].get(side)
            if wrist is not None and arm is not None:
                direction, _ = self.controller.compute_elbow_direction(np.zeros(3), wrist[0], arm, side)
                self.output["elbow"][side] = -direction
        for side in ("left", "right"):
            delta = self._target_delta(side)
            if delta is not None:
                self.trails[side].append(delta)

    def _format_info(self):
        lines = ["HAND TRACKERS (back of hand) · robot axes +X forward, +Y left, +Z up"]
        for side in ("left", "right"):
            role = f"{side}_wrist"
            pose = self.poses.get(role)
            if pose is None or self.reference is None or side not in self.output["wrist"]:
                lines.append(f"{side.upper()}: waiting for configured tracker")
                continue
            dp, dr = tracker_delta(pose, self.reference[role])
            target = self.output["wrist"][side]
            pos, euler = chest_pose_to_world(target[0], target[1], side, self.robot_config)
            init_pos, init_euler = chest_pose_to_world(
                self.robot_config.init_pos[side], self.robot_config.init_quat[side], side, self.robot_config
            )
            delta_rot = (Rotation.from_euler("xyz", euler, degrees=True) *
                         Rotation.from_euler("xyz", init_euler, degrees=True).inv()).as_euler("xyz", degrees=True)
            delta = self._target_delta(side)
            lines.append(f"{side.upper()} hand  tracker Δ PICO xyz: {fmt_vec(dp, 100, 1)} cm   Δrot: {fmt_vec(dr, 1, 1)}°")
            lines.append(f"  mapped target Δ xyz: {fmt_vec(delta, 1, 1)} cm   target Δrot XYZ: {fmt_vec(delta_rot, 1, 1)}°")
            lines.append(f"  target robot-base pose xyz: {fmt_vec(pos)} m   rot XYZ: {fmt_vec(euler, 1, 1)}°")
        lines.append("UPPER ARM TRACKERS (outer upper arm) · elbow direction constraint")
        for side in ("left", "right"):
            role = f"{side}_arm"
            pose = self.poses.get(role)
            if pose is None or self.reference is None:
                lines.append(f"{side.upper()} arm: waiting for configured tracker")
                continue
            dp = self.controller.pico_to_robot @ (pose[:3] - self.reference[role][:3])
            lines.append(f"{side.upper()} arm mapped Δ xyz: {fmt_vec(dp, 100, 1)} cm   IK elbow dir: {fmt_vec(self.output['elbow'].get(side, [0,0,0]), 1, 2)}")
        return "\n".join(lines)

    def update(self):
        current, frame = read_frame(self.sdk, self.serial_to_role)
        self._process_frame(current, frame)
        n = sum(role in self.poses for role in ROLES)
        age = time.monotonic() - self.last_fresh if self.last_fresh else float("inf")
        live = age < 0.25
        self.status.configure(
            text=f"{'LIVE' if live else 'WAITING / STALE'}   ·   {n}/4 trackers   ·   frame age {age*1000:.0f} ms"
        )
        self.info.configure(text=self._format_info() if self.reference is not None else
            "Waiting for all four configured trackers. Put on all trackers, select Object / Motion Tracking, and enable Send.")
        self.redraw()
        self.root.after(30, self.update)


def main():
    raw = yaml.safe_load(PICO_CONFIG.read_text()) or {}
    config = raw.get("pico_input_node", {}).get("ros__parameters", {})
    serials = {r: str(config.get(f"tracker_sn_{r}", "")).strip() for r in ROLES}
    missing = [r for r, sn in serials.items() if not sn or sn.startswith("YOUR_")]
    if missing or len(set(serials.values())) != 4:
        raise ValueError("Set four unique tracker SNs in pico_input.yaml: " + ", ".join(missing or ROLES))
    try:
        with socket.create_connection(("127.0.0.1", 60061), timeout=2):
            pass
    except OSError as exc:
        raise RuntimeError("PC Service is not listening on 127.0.0.1:60061. Start tools/pico_uv.sh service first.") from exc

    import xrobotoolkit_sdk as sdk
    sdk.init()
    try:
        controller, robot_config = load_controller(config)
        root = tk.Tk()
        PoseWindow(root, sdk, serials, controller, robot_config)
        root.mainloop()
    finally:
        sdk.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print(f"pico_pose_window: {exc}", file=sys.stderr)
        raise
