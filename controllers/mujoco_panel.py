"""Companion Tkinter Control Center for MuJoCo (HUD, driving, navigation, speed).
The head camera / lidar view lives in its own window (controllers/mujoco_camera_window.py)."""
import threading
import tkinter as tk
from tkinter import ttk

from controllers.mujoco_camera_window import CameraWindow

BG = "#eef2f6"
INK = "#182e43"
TEAL = "#096854"
MUTED = "#51677a"
WARN = "#a12b2d"


class MujocoControlPanel:
    def __init__(self, root: tk.Tk, runtime):
        self.root = root
        self.rt = runtime
        self.camera_window = None
        root.title("Unitree G1 — MuJoCo Control Panel")
        root.geometry("460x900")
        root.configure(bg=BG)
        root.option_add("*Font", ("Segoe UI", 9))

        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("TButton", padding=(6, 4))

        # Header
        head = tk.Frame(root, bg=INK, padx=14, pady=10)
        head.pack(fill="x")
        tk.Label(head, text="Unitree G1 · MuJoCo Panel", font=("Segoe UI", 13, "bold"), bg=INK, fg="white").pack(side="left")
        self.lbl_play = tk.Label(head, text="● RUNNING", bg=INK, fg="#6ee7b7", font=("Segoe UI", 9, "bold"))
        self.lbl_play.pack(side="right")

        # Scrollable body: everything below the header (small screens / long panel).
        outer = tk.Frame(root, bg=BG)
        outer.pack(fill="both", expand=True)
        canvas = tk.Canvas(outer, bg=BG, highlightthickness=0)
        bar = ttk.Scrollbar(outer, orient="vertical", command=canvas.yview)
        canvas.configure(yscrollcommand=bar.set)
        bar.pack(side="right", fill="y")
        canvas.pack(side="left", fill="both", expand=True)
        body = tk.Frame(canvas, bg=BG)
        body_id = canvas.create_window((0, 0), window=body, anchor="nw")
        body.bind("<Configure>", lambda _e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(body_id, width=e.width))
        root.bind_all("<MouseWheel>", lambda e: canvas.yview_scroll(int(-e.delta / 120), "units"))

        # 1. Telemetry HUD
        hud = tk.LabelFrame(body, text="Trạng thái Robot (Live HUD)", bg="white", fg=INK, padx=8, pady=6)
        hud.pack(fill="x", padx=10, pady=(8, 4))
        self.hud_vars = {}
        rows = [
            ("mode", "Chế độ"),
            ("state", "Trạng thái Nav"),
            ("pos", "Vị trí (X, Y, Z)"),
            ("vel", "Tốc độ / Hướng"),
            ("route", "Tuyến / Đích"),
            ("obs", "Người cản / FPS"),
        ]
        for i, (key, title) in enumerate(rows):
            tk.Label(hud, text=title + ":", bg="white", fg=MUTED, anchor="w").grid(row=i, column=0, sticky="w", padx=4, pady=1)
            var = tk.StringVar(value="—")
            self.hud_vars[key] = var
            tk.Label(hud, textvariable=var, bg="white", fg=INK, font=("Segoe UI", 9, "bold"), anchor="w").grid(row=i, column=1, sticky="w", padx=6, pady=1)
        hud.columnconfigure(1, weight=1)

        self.lbl_msg = tk.Label(body, text="", bg="#e2e8f0", fg=INK, anchor="w", padx=10, pady=4, wraplength=400, justify="left")
        self.lbl_msg.pack(fill="x", padx=10, pady=(0, 4))

        # 2. Camera Controls
        cam = tk.LabelFrame(body, text="Camera (MuJoCo 3D — Space: Khóa/Bỏ khóa)", bg="white", fg=INK, padx=8, pady=5)
        cam.pack(fill="x", padx=10, pady=4)
        for mode, label in (("free", "Free (Mặc định)"), ("follow", "Khóa Robot (Space)"), ("overview", "Overview")):
            ttk.Button(cam, text=label, command=lambda m=mode: self._set_cam(m)).pack(side="left", expand=True, fill="x", padx=3)
        ttk.Button(body, text="📷  Mở cửa sổ Camera & Lidar", command=self._open_camera).pack(fill="x", padx=10, pady=(0, 4))

        # 2b. Speed setup
        limit = float(getattr(runtime.patrol, "speed_limit", 0.22))
        self.verified = float(getattr(runtime.patrol, "verified_speed", 0.22))
        spd = tk.LabelFrame(body, text=f"Tốc độ di chuyển tự động (0.12 – {limit:.2f} m/s)", bg="white", fg=INK, padx=8, pady=6)
        spd.pack(fill="x", padx=10, pady=4)
        self.speed_var = tk.DoubleVar(value=float(runtime.patrol.config["local"]["max_speed_m_s"]))
        srow = tk.Frame(spd, bg="white")
        srow.pack(fill="x")
        tk.Scale(srow, from_=0.12, to=limit, resolution=0.01, orient="horizontal", variable=self.speed_var,
                 bg="white", highlightthickness=0, length=300, command=lambda _v: self._speed_hint()).pack(side="left", fill="x", expand=True)
        ttk.Button(srow, text="Áp dụng", command=self._apply_speed).pack(side="left", padx=(6, 0))
        prow = tk.Frame(spd, bg="white")
        prow.pack(fill="x", pady=(2, 0))
        for v in sorted({0.22, 0.4, 0.6, 0.8, limit}):
            if 0.12 <= v <= limit:
                ttk.Button(prow, text=f"{v:.2f}", width=6, command=lambda x=v: self._preset_speed(x)).pack(side="left", expand=True, fill="x", padx=2)
        self.lbl_speed = tk.Label(spd, text="", bg="white", fg=MUTED, anchor="w", justify="left", wraplength=400)
        self.lbl_speed.pack(fill="x", pady=(4, 0))
        self._speed_hint()

        # 3. Manual Driving (D-pad + Keyboard)
        drv = tk.LabelFrame(body, text="Lái thủ công (Giữ nút hoặc phím W/A/S/D / Mũi tên)", bg="white", fg=INK, padx=8, pady=6)
        drv.pack(fill="x", padx=10, pady=4)
        pad = tk.Frame(drv, bg="white")
        pad.pack()
        self._hold_btn(pad, "↖ Q", (0, 1, 0), 0, 0)
        self._hold_btn(pad, "▲ Tiến (W/↑)", (1, 0, 0), 0, 1)
        self._hold_btn(pad, "↗ E", (0, -1, 0), 0, 2)
        self._hold_btn(pad, "◄ Xoay trái (A/←)", (0, 0, 1), 1, 0)
        ttk.Button(pad, text="■ STOP (X)", command=self._stop).grid(row=1, column=1, padx=3, pady=3, sticky="ew")
        self._hold_btn(pad, "Xoay phải (D/→) ►", (0, 0, -1), 1, 2)
        ttk.Button(pad, text="Pause/Play", command=self._toggle_play).grid(row=2, column=0, padx=3, pady=3, sticky="ew")
        self._hold_btn(pad, "▼ Lùi (S/↓)", (-1, 0, 0), 2, 1)
        ttk.Button(pad, text="Reset (R)", command=self._reset).grid(row=2, column=2, padx=3, pady=3, sticky="ew")

        # 4. Multi-Route Navigation & Patrol Controls
        nav = tk.LabelFrame(body, text="Điều hướng & Tuần tra (Navigation)", bg="white", fg=INK, padx=8, pady=6)
        nav.pack(fill="x", padx=10, pady=4)
        top_nav = tk.Frame(nav, bg="white")
        top_nav.pack(fill="x", pady=(0, 4))
        tk.Label(top_nav, text="Tuyến:", bg="white", fg=INK).pack(side="left")
        self.route_var = tk.StringVar(value="room_1")
        route_choices = ["room_1", "room_2", "room_3", "room_4", "room_5", "alternate"]
        self.route_combo = ttk.Combobox(top_nav, textvariable=self.route_var, values=route_choices, state="readonly", width=13)
        self.route_combo.pack(side="left", padx=6)
        self.route_combo.bind("<<ComboboxSelected>>", lambda _e: self._select_route())
        ttk.Button(top_nav, text="Validate", command=self._validate).pack(side="left", padx=2)
        ttk.Button(top_nav, text="START Patrol", command=self._start_patrol).pack(side="left", padx=2)

        btn_nav = tk.Frame(nav, bg="white")
        btn_nav.pack(fill="x", pady=2)
        ttk.Button(btn_nav, text="Pause", command=self._pause_patrol).pack(side="left", expand=True, fill="x", padx=2)
        ttk.Button(btn_nav, text="Resume", command=self._resume_patrol).pack(side="left", expand=True, fill="x", padx=2)
        ttk.Button(btn_nav, text="Về Thang máy", command=lambda: self._go_room("Thang_May")).pack(side="left", expand=True, fill="x", padx=2)

        rooms_row = tk.Frame(nav, bg="white")
        rooms_row.pack(fill="x", pady=(4, 2))
        for i in range(1, 6):
            ttk.Button(rooms_row, text=f"Phòng {i}", command=lambda n=i: self._go_room(f"Phong_Hop_{n}")).pack(side="left", expand=True, fill="x", padx=2)
        extra_row = tk.Frame(nav, bg="white")
        extra_row.pack(fill="x", pady=(0, 2))
        ttk.Button(extra_row, text="Cửa Debug", command=lambda: self._go_room("Phong_Debug", "outside_door")).pack(side="left", expand=True, fill="x", padx=2)
        ttk.Button(extra_row, text="Vào Debug", command=lambda: self._go_room("Phong_Debug", "inside")).pack(side="left", expand=True, fill="x", padx=2)
        ttk.Button(extra_row, text="Khu Làm việc", command=lambda: self._go_room("Khu_Lam_Viec", "outside_door")).pack(side="left", expand=True, fill="x", padx=2)
        ttk.Button(extra_row, text="Khu Cafe", command=lambda: self._go_room("Khu_Vuc_Cafe", "inside")).pack(side="left", expand=True, fill="x", padx=2)

        blk_row = tk.Frame(nav, bg="white")
        blk_row.pack(fill="x", pady=(4, 0))
        ttk.Button(blk_row, text="+ Thêm người cản", command=self._spawn_blocker).pack(side="left", expand=True, fill="x", padx=2)
        ttk.Button(blk_row, text="× Bỏ người cản", command=self._clear_blockers).pack(side="left", expand=True, fill="x", padx=2)
        ttk.Button(blk_row, text="Cúi chào", command=self._bow_greet).pack(side="left", expand=True, fill="x", padx=2)
        ttk.Button(blk_row, text="Chào cửa phòng", command=self._test_greeting).pack(side="left", expand=True, fill="x", padx=2)
        box_row = tk.Frame(nav, bg="white")
        box_row.pack(fill="x", pady=(4, 0))
        ttk.Button(box_row, text="+ Thêm thùng hàng", command=self._spawn_box).pack(side="left", expand=True, fill="x", padx=2)
        ttk.Button(box_row, text="× Bỏ thùng hàng", command=self._clear_boxes).pack(side="left", expand=True, fill="x", padx=2)

        self.lbl_perc = tk.Label(body, text="", bg=BG, fg=MUTED, anchor="w", wraplength=410, justify="left")
        self.lbl_perc.pack(fill="x", padx=12, pady=(2, 8))

        # Keyboard bindings directly on the Control Panel too
        root.bind("<KeyPress>", self._on_tk_key)
        root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._open_camera()
        self._poll()

    def _hold_btn(self, parent, text, vel, row, col):
        btn = ttk.Button(parent, text=text)
        btn.grid(row=row, column=col, padx=3, pady=3, sticky="ew")
        btn.bind("<ButtonPress-1>", lambda _e, v=vel: self._start_hold(*v))
        btn.bind("<ButtonRelease-1>", lambda _e: self._end_hold())

    def _start_hold(self, dx, dy, dyaw):
        def _fn(rt):
            if rt.patrol.mode != "MANUAL":
                rt.patrol.stop("Manual button override")
                rt.patrol.selector.select("MANUAL")
            rt.greeting.cancel()
            fwd, back, strafe, yaw = rt.manual_speeds()
            vx = fwd if dx > 0 else (-back if dx < 0 else 0.0)
            vy = strafe * dy
            vyaw = yaw * dyaw
            rt.keys.hold(vx, vy, vyaw, "Panel hold")
            rt.status_message = f"MANUAL: vx={vx:+.2f}, vy={vy:+.2f}, yaw={vyaw:+.2f}"
        self.rt.post_action(_fn)

    def _end_hold(self):
        self.rt.post_action(lambda rt: rt.keys.release())

    def _on_tk_key(self, event):
        keysym = event.keysym
        mapping = {
            "Up": "UP", "Down": "DOWN", "Left": "LEFT", "Right": "RIGHT",
            "space": "SPACE", "p": "P", "P": "P", "w": "W", "W": "W", "s": "S", "S": "S",
            "a": "A", "A": "A", "d": "D", "D": "D", "q": "Q", "Q": "Q",
            "e": "E", "E": "E", "x": "X", "X": "X", "r": "R", "R": "R",
            "f": "F", "F": "F",
        }
        name = mapping.get(keysym)
        if name:
            self.rt.handle_key(name)

    def _open_camera(self):
        if self.camera_window is not None and not self.camera_window.closed:
            self.camera_window.win.lift()
            return
        self.camera_window = CameraWindow(self.root, self.rt)
        # Open beside the panel rather than on top of it.
        self.root.update_idletasks()
        self.camera_window.win.geometry(f"+{self.root.winfo_x() + self.root.winfo_width() + 12}+{self.root.winfo_y()}")

    def _speed_hint(self):
        v = float(self.speed_var.get())
        if v <= self.verified + 1e-9:
            self.lbl_speed.config(text=f"Chọn {v:.2f} m/s — trong mức đã kiểm chứng (≤ {self.verified:.2f} m/s).", fg=TEAL)
        else:
            self.lbl_speed.config(text=(f"Chọn {v:.2f} m/s — ⚠ CHƯA KIỂM CHỨNG (> {self.verified:.2f} m/s): quãng phanh dài hơn, "
                                        "robot dừng sớm hơn trước người/vật. Góc rẽ và đoạn cuối vẫn giới hạn 0.22 / 0.10 m/s."), fg=WARN)

    def _preset_speed(self, v):
        self.speed_var.set(v)
        self._apply_speed()

    def _apply_speed(self):
        v = round(float(self.speed_var.get()), 2)
        def _fn(rt):
            verified = rt.patrol.set_speed(v)
            rt.status_message = f"Tốc độ: {v:.2f} m/s" + ("" if verified else " (chưa kiểm chứng)")
        self.rt.post_action(_fn)
        self._speed_hint()

    def _set_cam(self, mode):
        def _fn(rt):
            rt.camera_mode = mode
            if mode == "overview":
                rt._overview_pending = True
            rt.status_message = f"Camera: {mode.upper()}"
        self.rt.post_action(_fn)

    def _toggle_play(self):
        self.rt.handle_key("P")

    def _stop(self):
        self.rt.handle_key("X")

    def _reset(self):
        self.rt.handle_key("R")

    def _select_route(self):
        mode = self.route_var.get()
        def _fn(rt):
            rt.patrol.select_route(mode)
            rt.status_message = f"Đã chọn tuyến: {mode}"
        self.rt.post_action(_fn)

    def _validate(self):
        def _fn(rt):
            plan = rt.patrol.validate_route()
            rt.status_message = f"Tuyến hợp lệ ({len(plan['path'])} điểm)"
        self.rt.post_action(_fn)

    def _start_patrol(self):
        def _fn(rt):
            rt.patrol.selector.select("AUTO PATROL")
            rt.patrol.start()
            rt.status_message = (f"Đi thẳng tới {rt.patrol.destination}" if rt.patrol.destination
                                 else f"Bắt đầu tuần tra: {rt.patrol.selected_route()}")
        self.rt.post_action(_fn)

    def _pause_patrol(self):
        self.rt.post_action(lambda rt: rt.patrol.pause("Paused from panel"))

    def _resume_patrol(self):
        self.rt.post_action(lambda rt: rt.patrol.resume())

    def _go_room(self, loc_id, placement=None):
        def _fn(rt):
            rt.patrol.navigate_to_location(loc_id, placement=placement)
            rt.status_message = f"Đang đi tới {loc_id}" + (f" ({placement})" if placement else "")
        self.rt.post_action(_fn)

    def _spawn_blocker(self):
        def _fn(rt):
            info = rt.patrol.blockers.spawn()
            x, y = info["position"]
            rt.status_message = f"Đã thêm người #{info['index']} tại ({x:.1f}, {y:.1f})"
        self.rt.post_action(_fn)

    def _clear_blockers(self):
        def _fn(rt):
            n = rt.patrol.blockers.clear()
            rt.status_message = f"Đã bỏ {n} người cản đường"
        self.rt.post_action(_fn)

    def _bow_greet(self):
        self.rt.post_action(lambda rt: rt.greeting.bow_greet())

    def _test_greeting(self):
        self.rt.post_action(lambda rt: rt.greeting.start("Phòng họp 1"))

    def _spawn_box(self):
        def _fn(rt):
            info = rt.patrol.boxes.spawn()
            x, y = info["position"]
            rt.status_message = f"Đã thêm thùng hàng #{info['index']} tại ({x:.1f}, {y:.1f})"
        self.rt.post_action(_fn)

    def _clear_boxes(self):
        def _fn(rt):
            n = rt.patrol.boxes.clear()
            rt.status_message = f"Đã bỏ {n} thùng hàng"
        self.rt.post_action(_fn)

    def _poll(self):
        if self.rt._stop_event.is_set():
            self.root.destroy()
            return
        snap = self.rt.ui_snapshot()
        self.lbl_play.config(
            text="● RUNNING" if snap["playing"] else "❚❚ PAUSED",
            fg="#6ee7b7" if snap["playing"] else "#fbbf24",
        )
        self.hud_vars["mode"].set(snap["mode"])
        self.hud_vars["state"].set(snap["state"] + (" [FAULT]" if snap["fault"] else ""))
        self.hud_vars["pos"].set(f"{snap['x']:.2f}, {snap['y']:.2f}, {snap['z']:.2f} m")
        self.hud_vars["vel"].set(f"{snap['speed']:.2f} m/s (đặt {snap['speed_setting']:.2f})  |  yaw {snap['yaw_deg']:+.0f}°")
        self.hud_vars["route"].set(f"{snap['route']}  →  {snap['destination']}")
        self.hud_vars["obs"].set(f"{snap['blockers']} người  |  {snap['fps']:.0f} Hz ({snap['inference_ms']:.1f} ms)")
        msg = snap["fault"] or snap["status_message"] or snap["reason"]
        self.lbl_msg.config(text=msg, fg=WARN if snap["fault"] else INK)

        _, dets = self.rt.get_head_frame()
        det_text = ", ".join(d["class_name"] for d in dets[:3]) if dets else "không thấy người/vật cản"
        self.lbl_perc.config(text=(f"Cảm biến: {snap['perception_status']} | {det_text} | "
                                   f"hành vi: {snap['behavior'] or '—'} | né tại chỗ: {snap['avoidance'] or '—'}"))

        self.root.after(100, self._poll)

    def _on_close(self):
        self.rt._stop_event.set()
        self.root.destroy()


def launch_panel_thread(runtime) -> threading.Thread:
    def _run():
        root = tk.Tk()
        MujocoControlPanel(root, runtime)
        root.mainloop()

    t = threading.Thread(target=_run, name="mujoco-control-panel", daemon=True)
    t.start()
    return t
