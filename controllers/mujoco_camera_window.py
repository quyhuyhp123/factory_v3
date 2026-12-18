"""Separate perception window: head camera (D435i) with detections, a top-down
view of the lidar + camera costmap, and the list of tracked people/objects."""
import math
import tkinter as tk

import numpy as np
from PIL import Image, ImageDraw, ImageTk

BG = "#0f172a"
PANEL = "#111827"
INK = "#e5e7eb"
MUTED = "#94a3b8"
LABELS_VI = {"person": "Người", "box": "Thùng hàng", "chair": "Ghế", "table": "Bàn", "unknown": "Vật cản"}


class CameraWindow:
    """Toplevel window; refreshes itself every 100 ms from runtime snapshots."""

    def __init__(self, master, runtime, on_close=None):
        self.rt = runtime
        self.on_close = on_close
        self.win = tk.Toplevel(master)
        self.win.title("Unitree G1 — Camera & Lidar")
        self.win.configure(bg=BG)
        self.win.geometry("1060x560")
        self.win.protocol("WM_DELETE_WINDOW", self.close)
        self._cam_photo = None
        self._map_photo = None
        self._shown = (None, None)        # (camera frame, costmap snapshot) last drawn
        self.closed = False
        self.rt.camera_view_open = True   # the navigation camera draws colour images again

        top = tk.Frame(self.win, bg=BG)
        top.pack(fill="both", expand=True, padx=10, pady=(10, 4))
        left = tk.Frame(top, bg=BG)
        left.pack(side="left", fill="both", expand=True)
        tk.Label(left, text="Camera đầu robot (D435i) — nhận diện + khoảng cách", bg=BG, fg=INK,
                 font=("Segoe UI", 10, "bold"), anchor="w").pack(fill="x")
        self.cam = tk.Label(left, bg=PANEL, width=640, height=362)
        self.cam.pack(fill="both", expand=True, pady=4)

        right = tk.Frame(top, bg=BG)
        right.pack(side="left", fill="y", padx=(10, 0))
        tk.Label(right, text="Costmap lidar + camera (nhìn từ trên, 10×10 m)", bg=BG, fg=INK,
                 font=("Segoe UI", 10, "bold"), anchor="w").pack(fill="x")
        self.map = tk.Label(right, bg=PANEL, width=360, height=360)
        self.map.pack(pady=4)
        legend = ("■ trắng: sàn đã thấy   ■ xám: chưa thấy   ■ đen: tường (bản đồ)\n"
                  "■ cam: vật cản   ■ đỏ: người   ● xanh: robot (vạch = hướng mặt)")
        tk.Label(right, text=legend, bg=BG, fg=MUTED, justify="left", font=("Segoe UI", 8)).pack(anchor="w")

        bottom = tk.Frame(self.win, bg=BG)
        bottom.pack(fill="x", padx=10, pady=(0, 10))
        self.status = tk.Label(bottom, text="Đang khởi tạo cảm biến…", bg=BG, fg=MUTED, anchor="w")
        self.status.pack(fill="x")
        self.objects = tk.Label(bottom, text="", bg=BG, fg=INK, anchor="w", justify="left", font=("Consolas", 9))
        self.objects.pack(fill="x")
        self._poll()

    # ---------------------------------------------------------------- drawing
    def _draw_map(self, view, size=360):
        snap = view["costmap"]
        if snap is None:
            return None
        state, n = snap["state"], snap["size_cells"]
        img = np.full((n, n, 3), 150, dtype=np.uint8)            # UNKNOWN: grey
        img[state == 1] = (245, 245, 245)                        # FREE: white
        img[snap["static_lethal"]] = (30, 30, 30)               # walls from the scanned map
        occupied = state == 2
        img[occupied] = (245, 158, 11)                           # obstacle: amber
        img[occupied & (snap["class_id"] == 0)] = (220, 38, 38)  # person: red
        # Array is [ix, iy] (x right, y up) -> image rows = -y.
        img = np.flipud(np.transpose(img, (1, 0, 2)))
        im = Image.fromarray(img).resize((size, size), Image.NEAREST)
        d = ImageDraw.Draw(im)
        res = snap["resolution_m"]; ox, oy = snap["origin_cell"]; scale = size / n

        def px(x, y):
            return (x / res - ox) * scale, size - (y / res - oy) * scale

        for o in view["obstacles"]:
            (x0, y0), (x1, y1) = o["bounds"]
            a, b = px(x0, y1), px(x1, y0)
            colour = "#ef4444" if o.get("kind") == "human" else "#f59e0b"
            d.rectangle([a, b], outline=colour, width=2)
            label = LABELS_VI.get(o.get("label"), o.get("label"))
            d.text((a[0], a[1] - 11), f"{label} {o.get('distance_m', 0):.1f}m", fill=colour)
            vx, vy = o.get("velocity", [0, 0])
            if o.get("dynamic"):
                cx, cy = px((x0 + x1) / 2, (y0 + y1) / 2)
                d.line([cx, cy, cx + vx * 2 / res * scale, cy - vy * 2 / res * scale], fill=colour, width=2)
        x, y, yaw = view["robot"]
        cx, cy = px(x, y); r = 0.45 / res * scale
        d.ellipse([cx - r, cy - r, cx + r, cy + r], outline="#22d3ee", width=2)
        d.line([cx, cy, cx + math.cos(yaw) * r * 1.8, cy - math.sin(yaw) * r * 1.8], fill="#22d3ee", width=3)
        return im

    def _poll(self):
        if self.closed:
            return
        if self.rt._stop_event.is_set():
            self.close()
            return
        try:
            # New images come with each sensor update (~5 per second): redraw only then.
            frame, dets = self.rt.get_head_frame()
            view = self.rt.get_perception_view()
            if frame is not None and frame is not self._shown[0]:
                img = Image.fromarray(frame)
                w = max(320, self.cam.winfo_width()); h = int(w * img.height / img.width)
                self._cam_photo = ImageTk.PhotoImage(img.resize((w, h), Image.BILINEAR))
                self.cam.config(image=self._cam_photo)
            if view["costmap"] is not None and view["costmap"] is not self._shown[1]:
                self._map_photo = ImageTk.PhotoImage(self._draw_map(view))
                self.map.config(image=self._map_photo)
            self._shown = (frame, view["costmap"])
            self.status.config(text=f"{self.rt.perception_status}  |  nguồn: {view['source']}  |  "
                                    f"lidar {view['lidar_points']} điểm  |  cập nhật {view['timing_ms']:.0f} ms")
            rows = []
            for o in sorted(view["obstacles"], key=lambda o: o.get("distance_m", 0))[:6]:
                label = LABELS_VI.get(o.get("label"), o.get("label"))
                move = f"đang đi {math.hypot(*o['velocity']):.1f} m/s" if o.get("dynamic") else "đứng yên"
                rows.append(f"{label:<11} {o.get('distance_m', 0):5.1f} m   {move:<16} nguồn: {o.get('source', '')}")
            self.objects.config(text="\n".join(rows) if rows else "Không thấy người / vật cản nào ngoài bản đồ.")
        except Exception as exc:  # never let the viewer crash the panel
            self.status.config(text=f"Lỗi hiển thị: {exc}")
        self.win.after(100, self._poll)

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.rt.camera_view_open = False
        try:
            self.win.destroy()
        except tk.TclError:
            pass
        if self.on_close:
            self.on_close()
