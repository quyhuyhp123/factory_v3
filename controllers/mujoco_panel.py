"""Companion Tkinter Control Center for MuJoCo (HUD, driving, navigation, speed).
The head camera / lidar view lives in its own window (controllers/mujoco_camera_window.py)."""
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

from controllers.fetch_task import RETURN_HOME
from controllers.inspire_hand import HAND_OPTIONS
from controllers.locomotion_switch import BACKENDS
from controllers.mujoco_camera_window import CameraWindow

HOME_LABEL = "Về chỗ cũ"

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

        # 1b. Locomotion controller: RL Locomotion or SONIC
        ctl = tk.LabelFrame(body, text="Bộ điều khiển chuyển động", bg="white", fg=INK, padx=8, pady=6)
        ctl.pack(fill="x", padx=10, pady=4)
        crow = tk.Frame(ctl, bg="white")
        crow.pack(fill="x")
        self.ctl_ids = {label: key for key, label in BACKENDS.items()}
        self.ctl_var = tk.StringVar(value=BACKENDS[runtime.policy.active_name])
        self.ctl_combo = ttk.Combobox(crow, textvariable=self.ctl_var, values=list(BACKENDS.values()), state="readonly", width=18)
        self.ctl_combo.pack(side="left")
        self.ctl_combo.bind("<<ComboboxSelected>>", lambda _e: self._select_controller())
        self.lbl_ctl = tk.Label(crow, text="", bg="white", fg=TEAL, anchor="w", font=("Segoe UI", 9, "bold"))
        self.lbl_ctl.pack(side="left", padx=8)
        tk.Label(ctl, text="Chỉ đổi khi robot đứng yên. Đổi xong robot giữ nguyên tư thế rồi chạy bằng bộ điều khiển mới.",
                 bg="white", fg=MUTED, anchor="w", justify="left", wraplength=400).pack(fill="x", pady=(4, 0))

        # 1c. Robot hands: Inspire RH56DFTP or the original rubber hands (rebuilds the robot model)
        hnd = tk.LabelFrame(body, text="Bàn tay robot", bg="white", fg=INK, padx=8, pady=6)
        hnd.pack(fill="x", padx=10, pady=4)
        self.hand_ids = {label: key for key, label in HAND_OPTIONS.items()}
        self.hand_var = tk.StringVar(value=HAND_OPTIONS[getattr(runtime, "hands", "inspire")])
        self.hand_combo = ttk.Combobox(hnd, textvariable=self.hand_var, values=list(HAND_OPTIONS.values()),
                                       state="readonly", width=24)
        self.hand_combo.pack(anchor="w")
        self.hand_combo.bind("<<ComboboxSelected>>", lambda _e: self._select_hands())
        tk.Label(hnd, text="Đổi tay sẽ khởi động lại mô phỏng: robot về vị trí xuất phát, chuyến đi đang chạy bị hủy.",
                 bg="white", fg=MUTED, anchor="w", justify="left", wraplength=400).pack(fill="x", pady=(4, 0))

        # 1d. Water bottle: in the simulation or not, and where it stands (picked up with the Inspire hands, RL or SONIC)
        obj = tk.LabelFrame(body, text="Chai nước (cầm nắm: tay Inspire, RL hoặc SONIC)", bg="white", fg=INK, padx=8, pady=6)
        obj.pack(fill="x", padx=10, pady=4)
        on = bool(runtime.scene_objects)
        self.obj_on = tk.BooleanVar(value=on)
        ttk.Checkbutton(obj, text="Có chai nước trong mô phỏng", variable=self.obj_on,
                        command=self._toggle_objects).pack(anchor="w")
        self.desks = {name: (loc, area) for loc, name, area in runtime.object_desks()}
        first = runtime.scene_objects[0] if runtime.scene_objects else None
        here = (runtime.object_location(first) or first.get("location_id")) if first else None
        start = next((name for name, (loc, _) in self.desks.items() if loc == here), next(iter(self.desks), ""))
        orow = tk.Frame(obj, bg="white")
        orow.pack(fill="x", pady=(4, 0))
        tk.Label(orow, text="Bàn", bg="white").pack(side="left")
        self.desk_var = tk.StringVar(value=start)
        self.desk_combo = ttk.Combobox(orow, textvariable=self.desk_var, values=list(self.desks), state="readonly", width=13)
        self.desk_combo.pack(side="left", padx=(4, 8))
        self.desk_combo.bind("<<ComboboxSelected>>", lambda _e: self._desk_selected())
        live = runtime.object_info()
        xy = ((live[0]["x"], live[0]["y"]) if live else
              self.desks[start][1]["spot"] if start else (0.0, 0.0))
        self.obj_x, self.obj_y = tk.StringVar(value=f"{xy[0]:.2f}"), tk.StringVar(value=f"{xy[1]:.2f}")
        tk.Label(orow, text="X", bg="white").pack(side="left")
        self.ent_x = ttk.Entry(orow, textvariable=self.obj_x, width=7)
        self.ent_x.pack(side="left", padx=(2, 6))
        tk.Label(orow, text="Y", bg="white").pack(side="left")
        self.ent_y = ttk.Entry(orow, textvariable=self.obj_y, width=7)
        self.ent_y.pack(side="left", padx=(2, 6))
        self.btn_place = ttk.Button(orow, text="Đặt chai", command=self._place_object)
        self.btn_place.pack(side="left", expand=True, fill="x")
        self.lbl_obj_range = tk.Label(obj, text="", bg="white", fg=MUTED, anchor="w", justify="left", wraplength=400)
        self.lbl_obj_range.pack(fill="x", pady=(4, 0))
        self.lbl_obj = tk.Label(obj, text="", bg="white", fg=TEAL, anchor="w", justify="left", wraplength=400,
                                font=("Segoe UI", 9, "bold"))
        self.lbl_obj.pack(fill="x", pady=(2, 0))
        self.obj_msg = ""                     # last "Đặt chai" result (set on the simulation thread)
        self.lbl_obj_msg = tk.Label(obj, text="", bg="white", fg=INK, anchor="w", justify="left", wraplength=400)
        self.lbl_obj_msg.pack(fill="x")
        # The whole chain in one command (controllers/fetch_task.py): to the desk the bottle stands on, pick it
        # up, arm down for the walk, carry, arm up, put it down at the destination (or back at its own place).
        frow = tk.Frame(obj, bg="white")
        frow.pack(fill="x", pady=(6, 0))
        tk.Label(frow, text="Mang chai tới", bg="white").pack(side="left")
        self.fetch_dests = {name: loc for name, (loc, _) in self.desks.items()}
        self.fetch_dests[HOME_LABEL] = RETURN_HOME
        self.fetch_var = tk.StringVar(value=next((n for n in self.fetch_dests if n != start), HOME_LABEL))
        self.fetch_combo = ttk.Combobox(frow, textvariable=self.fetch_var, values=list(self.fetch_dests),
                                        state="readonly", width=15)
        self.fetch_combo.pack(side="left", padx=(4, 8))
        self.btn_fetch = ttk.Button(frow, text="Bắt đầu mang chai", command=self._start_fetch)
        self.btn_fetch.pack(side="left", expand=True, fill="x")
        self.fetch_msg = ""                   # refusal of the last "Bắt đầu mang chai" (simulation thread)
        self.lbl_fetch = tk.Label(obj, text="", bg="white", fg=INK, anchor="w", justify="left", wraplength=400)
        self.lbl_fetch.pack(fill="x", pady=(2, 0))
        tk.Label(obj, text="Robot tự đi tới bàn đang có chai, cầm lên, hạ tay về tư thế cầm thoải mái khi đi, tới nơi "
                           "nâng tay lên rồi đặt chai. Cần tay Inspire (RL hoặc SONIC); STOP để dừng (chai vẫn trong tay). "
                           "Bật / tắt chai sẽ khởi động lại mô phỏng.",
                 bg="white", fg=MUTED, anchor="w", justify="left", wraplength=400).pack(fill="x", pady=(4, 0))
        for w in (self.desk_combo, self.fetch_combo):
            w.config(state="readonly" if on else "disabled")
        for w in (self.ent_x, self.ent_y, self.btn_place, self.btn_fetch):
            w.config(state="normal" if on else "disabled")
        self._desk_selected(fill=False)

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
        # The slider applies itself shortly after it stops moving: a value that was only dragged
        # (without "Áp dụng") used to leave the robot at its old speed (0.22 m/s after start-up).
        self._speed_job = None             # pending auto-apply (after id)
        self._speed_sent_v = None          # value sent to the robot, until the robot reports it
        self._speed_sent_t = 0.0           # when it was sent
        self._speed_seen = float(self.speed_var.get())   # robot's speed setting at the last poll
        srow = tk.Frame(spd, bg="white")
        srow.pack(fill="x")
        tk.Scale(srow, from_=0.12, to=limit, resolution=0.01, orient="horizontal", variable=self.speed_var,
                 bg="white", highlightthickness=0, length=300, command=self._speed_changed).pack(side="left", fill="x", expand=True)
        ttk.Button(srow, text="Áp dụng", command=self._apply_speed).pack(side="left", padx=(6, 0))
        prow = tk.Frame(spd, bg="white")
        prow.pack(fill="x", pady=(2, 0))
        for v in sorted({0.22, 0.4, 0.6, 0.8, limit}):
            if 0.12 <= v <= limit:
                ttk.Button(prow, text=f"{v:.2f}", width=6, command=lambda x=v: self._preset_speed(x)).pack(side="left", expand=True, fill="x", padx=2)
        self.lbl_speed_now = tk.Label(spd, text="", bg="white", fg=TEAL, anchor="w", font=("Segoe UI", 9, "bold"))
        self.lbl_speed_now.pack(fill="x", pady=(4, 0))
        self.lbl_speed = tk.Label(spd, text="", bg="white", fg=MUTED, anchor="w", justify="left", wraplength=400)
        self.lbl_speed.pack(fill="x", pady=(2, 0))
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

        # 4. Navigation to named places
        nav = tk.LabelFrame(body, text="Điều hướng (Navigation)", bg="white", fg=INK, padx=8, pady=6)
        nav.pack(fill="x", padx=10, pady=4)
        btn_nav = tk.Frame(nav, bg="white")
        btn_nav.pack(fill="x", pady=2)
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
                                        "robot dừng sớm hơn trước người/vật. Đây là tốc độ trên đoạn thẳng: robot vẫn tự "
                                        "chậm lại ở khúc cua (~0.35–0.45 m/s) và đoạn cuối trước đích (0.10 m/s)."), fg=WARN)

    def _speed_changed(self, _value=None):
        """Slider moved: show the hint now, apply once the slider rests for a moment."""
        self._speed_hint()
        if self._speed_job is not None:
            self.root.after_cancel(self._speed_job)
        self._speed_job = self.root.after(400, self._apply_speed)

    def _preset_speed(self, v):
        self.speed_var.set(v)
        self._apply_speed()

    def _apply_speed(self):
        if self._speed_job is not None:
            self.root.after_cancel(self._speed_job)
            self._speed_job = None
        v = round(float(self.speed_var.get()), 2)
        def _fn(rt):
            verified = rt.patrol.set_speed(v)
            rt.status_message = f"Tốc độ: {v:.2f} m/s" + ("" if verified else " (chưa kiểm chứng)")
        self.rt.post_action(_fn)
        self._speed_sent_v, self._speed_sent_t = v, time.monotonic()
        self._speed_hint()

    def _sync_speed(self, applied):
        """Show the speed the robot really uses; follow changes made elsewhere (chat agent)."""
        applied = round(float(applied), 2)
        changed = abs(applied - self._speed_seen) >= 0.005
        self._speed_seen = applied
        if self._speed_sent_v is not None and abs(applied - self._speed_sent_v) < 0.005:
            self._speed_sent_v = None                            # the robot took the panel's value
        elif changed and self._speed_job is None:
            self._speed_sent_v = None                            # set elsewhere: the slider follows
            self.speed_var.set(applied)
            self._speed_hint()
        slider = round(float(self.speed_var.get()), 2)
        waiting = self._speed_sent_v is not None and time.monotonic() - self._speed_sent_t < 1.5
        if self._speed_job is not None or waiting:
            text, color = f"⏳ Đang áp dụng {slider:.2f} m/s…", MUTED
        elif abs(slider - applied) < 0.005:
            text, color = f"✔ Robot đang dùng tốc độ {applied:.2f} m/s", TEAL
        else:
            text, color = (f"✖ Chưa áp dụng được {slider:.2f} m/s — robot vẫn dùng {applied:.2f} m/s "
                           "(xem thông báo ở trên, ví dụ đang FAULT thì bấm Reset)"), WARN
        self.lbl_speed_now.config(text=text, fg=color)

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

    def _select_controller(self):
        name = self.ctl_ids[self.ctl_var.get()]
        self.lbl_ctl.config(text="Đang chuyển…", fg=MUTED)
        self.rt.post_action(lambda rt: rt.select_controller(name))

    def _select_hands(self):
        kind = self.hand_ids[self.hand_var.get()]
        current = getattr(self.rt, "hands", "inspire")
        if kind == current:
            return
        if not messagebox.askyesno("Đổi bàn tay robot",
                                   f"Chuyển sang {HAND_OPTIONS[kind]}?\n\n"
                                   "Mô phỏng sẽ khởi động lại với mô hình robot mới.",
                                   parent=self.root):
            self.hand_var.set(HAND_OPTIONS[current])
            return
        self.rt.post_action(lambda rt: rt.request_hands(kind))

    def _toggle_objects(self):
        on = bool(self.obj_on.get())
        question = "Thêm chai nước vào mô phỏng?" if on else "Bỏ chai nước khỏi mô phỏng?"
        if not messagebox.askyesno("Chai nước", question + "\n\nMô phỏng sẽ khởi động lại: robot về vị trí xuất phát, "
                                   "chuyến đi đang chạy bị hủy.", parent=self.root):
            self.obj_on.set(not on)
            return
        self.rt.post_action(lambda rt: rt.request_manipulation(on))

    def _desk_selected(self, fill=True):
        """Show where the bottle may stand on the chosen desk; fill=True: X / Y to that desk's usual spot."""
        desk = self.desks.get(self.desk_var.get())
        if desk is None:
            self.lbl_obj_range.config(text="Không có bàn nào để đặt chai.")
            return
        _, a = desk
        if fill:
            self.obj_x.set(f"{a['spot'][0]:.2f}")
            self.obj_y.set(f"{a['spot'][1]:.2f}")
        hands = "" if getattr(self.rt, "hands", "inspire") == "inspire" else "  Tay cao su không cầm được chai: đổi sang tay Inspire."
        self.lbl_obj_range.config(text=(f"Đặt được: X {a['x'][0]:.2f} … {a['x'][1]:.2f}, Y {a['y'][0]:.2f} … {a['y'][1]:.2f} "
                                        f"(mét; mặt bàn cao {a['z']:.3f} m, sát mép phía lối đi).{hands}"))

    def _place_object(self):
        if not self.rt.scene_objects:
            return
        loc = self.desks.get(self.desk_var.get(), (None,))[0]
        try:
            x, y = (float(v.get().strip().replace(",", ".")) for v in (self.obj_x, self.obj_y))
        except ValueError:
            self.obj_msg = "Toạ độ X, Y phải là số (mét), vd X -9.00, Y 16.98."
            return
        obj_id = self.rt.scene_objects[0]["id"]

        def _fn(rt):
            try:
                self.obj_msg = rt.place_object(obj_id, x, y, loc)
            except ValueError as exc:
                self.obj_msg = f"Không đặt được chai: {exc}"
                rt.status_message = self.obj_msg
        self.obj_msg = "Đang đặt chai…"
        self.rt.post_action(_fn)

    def _start_fetch(self):
        """Run the whole chain: pick the bottle up where it stands, bring it to the chosen desk / back home."""
        if not self.rt.scene_objects:
            return
        dest = self.fetch_dests.get(self.fetch_var.get())
        obj_id = self.rt.scene_objects[0]["id"]

        def _fn(rt):
            reason = rt.fetch.start(obj_id, dest)
            self.fetch_msg = f"Không mang được chai: {reason}" if reason else ""
            if reason:
                rt.status_message = self.fetch_msg
        self.fetch_msg = ""
        self.rt.post_action(_fn)

    def _go_room(self, loc_id, placement=None):
        def _fn(rt):
            if rt.fetch.active:
                rt.status_message = "Robot đang mang chai nước: chờ xong hoặc bấm STOP rồi mới đi chỗ khác."
                return
            if rt.grasp.giving:
                rt.status_message = "Robot đang đưa chai cho người nhận: chờ xong rồi mới đi chỗ khác."
                return
            if rt.grasp.holding is not None:          # the hand holds the bottle: carry it there for a person
                reason = rt.fetch.start(rt.grasp.holding["id"],
                                        deliver={"location_id": loc_id, "placement": placement})
                if reason:
                    rt.status_message = reason
                return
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
        self._sync_speed(snap["speed_setting"])
        self.hud_vars["route"].set(f"{snap['route']}  →  {snap['destination']}")
        self.hud_vars["obs"].set(f"{snap['blockers']} người  |  {snap['fps']:.0f} Hz ({snap['inference_ms']:.1f} ms)")
        active = snap["controller"]
        if self.ctl_var.get() != active and self.root.focus_get() is not self.ctl_combo:
            self.ctl_var.set(active)          # a refused switch falls back to the active controller
        self.lbl_ctl.config(text=f"● Đang chạy: {active}", fg=TEAL)
        msg = snap["fault"] or snap["status_message"] or snap["reason"]
        self.lbl_msg.config(text=msg, fg=WARN if snap["fault"] else INK)

        objs = snap.get("objects") or []
        if objs:
            o = objs[0]
            tilt = f", nghiêng {o['tilt_deg']:.0f}°" if o["tilt_deg"] > 10.0 else ""
            if o.get("given"):
                self.lbl_obj.config(text=f"● {o['name']}: đã đưa cho người nhận — chọn bàn rồi bấm "
                                         f"\"Đặt chai\" để có chai lại trên bàn.")
            else:
                self.lbl_obj.config(text=f"● {o['name']}: X {o['x']:.2f}   Y {o['y']:.2f}   Z {o['z']:.2f} m  —  "
                                         f"{o['where'] or 'không ở trên bàn'}{tilt}")
        else:
            self.lbl_obj.config(text="Chưa có chai nước: tích ô bên trên để thêm (mô phỏng khởi động lại).")
        self.lbl_obj_msg.config(text=self.obj_msg, fg=WARN if self.obj_msg.startswith(("Không", "Toạ độ")) else INK)
        fetch = snap.get("fetch") or {}
        pose = {"walk": "tay ở tư thế cầm khi đi", "desk": "tay ở tư thế đặt",
                "offer": "tay đưa ra chờ người nhận"}.get(fetch.get("carry_pose"), "")
        if fetch.get("step"):
            self.fetch_msg = ""                            # an older refusal no longer applies
            text, color = f"▶ Đang chạy: {fetch['step']}" + (f" ({pose})" if pose else ""), TEAL
        elif self.fetch_msg:
            text, color = self.fetch_msg, WARN
        elif fetch.get("result"):
            ok, message = fetch["result"]
            text, color = ("✓ " if ok else "✗ ") + message, (TEAL if ok else WARN)
        else:
            text, color = (f"Chai đang trong tay ({pose})." if pose else ""), INK
        self.lbl_fetch.config(text=text, fg=color)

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
