"""Desktop controls and result analysis for the 14 DOF lab."""

from copy import deepcopy
from datetime import datetime
from pathlib import Path
from shutil import copy2, copytree
from tempfile import TemporaryDirectory
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import numpy as np

from ._vendor.lapsim.aero import read_aero_coefficients
from ._vendor.lapsim.motor import load_motor_curve
from ._vendor.suspension.project import CORNERS

from .aero_setup import modal_defaults
from .driving_scene import DrivingGeometry
from .driving_test import DrivingTest
from .geometry_tables import AXES, DELTA_OUTPUTS, OUTPUTS, TITLES, read_table, write_template
from .manual_drive import BRAKE_RESPONSE_S, STEER_RESPONSE_S, THROTTLE_RESPONSE_S, ManualDrive
from .model import Vehicle14DOF, default_desktop_config, slip_control_settings
from .resources import DEFAULT_TRACK, LAB, RESULTS, SKIDPAD
from .suspension_editor import SuspensionEditor
from .track import DEFAULT_TRACK_WIDTH_M, Track
from .workbench import Profile, number, write_csv


BACKGROUND = "#edf2f6"
INK = "#142b41"
ACCENT = "#17656a"
OPEN_PAD = "開放試車場"
CUSTOM_TRACK = "自訂封閉賽道"
BUILT_IN_TRACKS = {"FSAE A 2025 賽道": DEFAULT_TRACK, "9.125 m 定圓": SKIDPAD}
COURSES = (*BUILT_IN_TRACKS, CUSTOM_TRACK, OPEN_PAD)
BODY = (
    ("m", "含駕駛總質量 (kg)"), ("h_cg", "重心高度 (m)"),
    ("lf", "重心至前軸 (m)"), ("lr", "重心至後軸 (m)"),
    ("tf", "前輪距 (m)"), ("tr", "後輪距 (m)"),
    ("Ixx", "簧上側傾慣量 (kg·m²)"), ("Iyy", "簧上俯仰慣量 (kg·m²)"),
)
POWER = (
    ("dc_voltage", "匯流排電壓 (V)"), ("gear_ratio", "減速比"),
    ("gear_efficiency", "傳動效率 (0–1)"),
)
HYDRAULIC_AXLES = (
    ("master_diameter_m", "總泵活塞直徑 (mm)", 1000., False),
    ("caliper_diameter_m", "卡鉗活塞直徑 (mm)", 1000., False),
    ("pistons", "每輪卡鉗活塞數", 1., True),
    ("disc_diameter_m", "碟盤有效摩擦直徑 (mm)", 1000., False),
)
AERO_BASE = (
    ("rho", "空氣密度 (kg/m³)"), ("area", "參考面積 (m²)"),
    ("CL0", "基準升力係數 CL₀"), ("CD0", "基準阻力係數 CD₀"),
)
AERO_BALANCE = (
    ("front_balance", "基準前軸下壓比例 (0–1)"), ("cop_z", "基準作用點離地高度 (m)"),
    ("K_balance_pitch", "前後分配俯仰敏感度 (1/rad)"),
    ("K_balance_roll", "左右分配側傾敏感度 (1/rad)"),
)
AERO_SENSITIVITY = (
    ("Kh", "高度｜升力一次 Kh (1/m)"), ("Khh", "高度｜升力二次 Khh (1/m²)"),
    ("Kp", "俯仰｜升力一次 Kp (1/rad)"), ("Kpp", "俯仰｜升力二次 Kpp (1/rad²)"),
    ("Kr", "側傾｜升力一次 Kr (1/rad)"), ("Krr", "側傾｜升力二次 Krr (1/rad²)"),
    ("Kd_h", "高度｜阻力 Kd_h (1/m)"), ("Kd_p", "俯仰｜阻力 Kd_p (1/rad)"),
    ("Kd_r", "側傾｜阻力 Kd_r (1/rad)"),
)
WHEELS = (
    ("mu", "簧下質量 (kg)"), ("k", "垂向剛性 (N/mm)"), ("c", "垂向阻尼 (N·s/m)"),
    ("wheel_inertia_kg_m2", "自轉慣量 (kg·m²)"), ("tire_pressure_kpa", "胎壓 (kPa)"),
    ("static_camber_deg", "靜態外傾 (°)"), ("drive_scale", "扭矩倍率 (0–1)"),
)
GEOMETRY = (
    ("h_rc_f", "前 Roll Center (mm)", 1000.), ("h_rc_r", "後 Roll Center (mm)", 1000.),
    ("dive_front", "煞車｜前 Anti-dive (%)", 100.), ("lift_rear", "煞車｜後 Anti-lift (%)", 100.),
    ("lift_front", "加速｜前 Anti-lift (%)", 100.), ("squat_rear", "加速｜後 Anti-squat (%)", 100.),
)


class Workbench:
    def __init__(self, root, config_path=None):
        self.root = root
        self.profile = Profile.load(default_desktop_config() if config_path is None else config_path)
        self.drive_snapshot = None
        self.fields = {}
        self.source_vars = {}
        self.geometry_fields = {}
        self.gain_fields = {}
        self.geometry_entries = {}
        self.gain_entries = []
        self.geometry_tables = {}
        self.hydraulic_fields = {}
        self.slip_fields = {}
        self.run_fields = {}
        self.status = tk.StringVar(value="就緒")
        self.profile_label = tk.StringVar()
        root.title("Vehicle14DOFLab ｜ 試駕工作台")
        root.geometry("1240x850")
        root.minsize(1060, 700)
        root.configure(background=BACKGROUND)
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.style()
        self.layout()
        self.fill_profile()
        self.update_course_preview()

    def style(self):
        style = ttk.Style(self.root)
        style.theme_use("clam")
        self.root.option_add("*Font", ("Microsoft JhengHei UI", 10))
        style.configure(".", background=BACKGROUND, foreground=INK)
        style.configure("TEntry", padding=4, fieldbackground="white")
        style.configure("Compact.TEntry", padding=(4, 2))
        style.configure("TCombobox", padding=4, fieldbackground="white")
        style.configure("TButton", padding=(9, 5))
        style.configure("Run.TButton", background=ACCENT, foreground="white", padding=(14, 8))
        style.map("Run.TButton", background=[("active", "#20777b"), ("disabled", "#859ba6")])
        style.configure("TNotebook", borderwidth=0)
        style.configure("TNotebook.Tab", padding=(11, 7))
        style.map("TNotebook.Tab", background=[("selected", "white")])
        style.configure("Heading.TLabel", font=("Microsoft JhengHei UI", 15, "bold"))

    def layout(self):
        header = tk.Frame(self.root, bg=INK, padx=20, pady=12)
        header.pack(fill="x")
        tk.Label(header, text="VEHICLE DYNAMICS  /  14 DOF", bg=INK, fg="white",
                 font=("Segoe UI", 17, "bold")).pack(side="left")
        tk.Label(header, textvariable=self.profile_label, bg=INK, fg="#b9d8df",
                 font=("Segoe UI", 10)).pack(side="right")
        workspace = ttk.Frame(self.root, padding=14)
        workspace.pack(fill="both", expand=True)
        workspace.columnconfigure(1, weight=1)
        workspace.rowconfigure(0, weight=1)
        left = ttk.Frame(workspace, width=435)
        left.grid(row=0, column=0, sticky="nsw", padx=(0, 12))
        left.grid_propagate(False)
        left.columnconfigure(0, weight=1)
        left.rowconfigure(2, weight=1)
        ttk.Label(left, text="試駕設定", style="Heading.TLabel").grid(row=0, column=0, sticky="w")
        actions = ttk.Frame(left, padding=(0, 6))
        actions.grid(row=1, column=0, sticky="ew")
        for label, command in (("開啟設定", self.open_profile), ("另存設定", self.save_profile),
                               ("載入 LP03", lambda: self.load_profile(default_desktop_config()))):
            ttk.Button(actions, text=label, command=command).pack(side="left", padx=(0, 4))
        tabs = ttk.Notebook(left)
        tabs.grid(row=2, column=0, sticky="nsew")
        pages = {}
        for title in ("工況", "車身", "動力／空力", "四輪", "懸吊", "懸吊幾何", "煞車"):
            page = ttk.Frame(tabs, padding=10)
            tabs.add(page, text=title)
            pages[title] = page
        self.scenario_page(pages["工況"])
        self.scalar_page(pages["車身"], "vehicle", BODY)
        self.scalar_page(pages["車身"], "config", (("yaw_inertia_kg_m2", "偏航等效慣量 (kg·m²)"),), len(BODY))
        self.power_page(pages["動力／空力"])
        self.wheel_page(pages["四輪"])
        self.suspension_editor = SuspensionEditor(pages["懸吊"])
        self.geometry_page(pages["懸吊幾何"])
        self.brake_page(pages["煞車"])
        self.driving = DrivingTest(workspace, start=self.prepare_drive, save=self.save_drive)
        self.driving.grid(row=0, column=1, sticky="nsew")
        footer = ttk.Frame(self.root, padding=(15, 4, 15, 9))
        footer.pack(fill="x")
        ttk.Label(footer, textvariable=self.status).pack(side="left")

    @staticmethod
    def entry(parent, row, label, variable, *, column=0, width=15):
        ttk.Label(parent, text=label).grid(row=row, column=column, sticky="w", pady=2, padx=(0, 6))
        item = ttk.Entry(parent, textvariable=variable, width=width)
        item.grid(row=row, column=column + 1, sticky="ew", pady=2)
        return item

    def scenario_page(self, page):
        page.columnconfigure(1, weight=1)
        self.course = tk.StringVar(value=COURSES[0])
        ttk.Label(page, text="試駕場地").grid(row=0, column=0, sticky="w")
        courses = ttk.Combobox(page, state="readonly", values=COURSES, textvariable=self.course)
        courses.grid(row=0, column=1, sticky="ew")
        courses.bind("<<ComboboxSelected>>", self.change_course)
        defaults = (
            ("track", "賽道 CSV", str(DEFAULT_TRACK)),
            ("width", "賽道寬度 (m)", DEFAULT_TRACK_WIDTH_M),
            ("initial", "起步車速 (km/h)", 0),
            ("step", "積分步長 (s)", .005),
            ("throttle_response_s", "油門反應時間 (s)", THROTTLE_RESPONSE_S),
            ("brake_response_s", "煞車反應時間 (s)", BRAKE_RESPONSE_S),
            ("steer_response_s", "轉向反應時間 (s)", STEER_RESPONSE_S),
        )
        self.run_entries = {}
        for row, (key, label, value) in enumerate(defaults, 1):
            var = tk.StringVar(value=value)
            self.run_fields[key] = var
            self.run_entries[key] = self.entry(page, row, label, var)
        self.track_button = ttk.Button(page, text="瀏覽…", command=self.choose_track)
        self.track_button.grid(row=1, column=2, padx=(4, 0))
        ttk.Label(page, text="反應時間為指令從零到全量所需秒數，填 0 可立即到位。",
                  wraplength=390).grid(row=len(defaults) + 1, column=0, columnspan=3, sticky="w", pady=(8, 0))
        self.change_course()

    def change_course(self, _event=None):
        course = self.course.get()
        state = "normal" if course == CUSTOM_TRACK else "disabled"
        self.run_entries["track"].configure(state=state)
        self.track_button.configure(state=state)
        self.run_entries["width"].configure(state="disabled" if course == OPEN_PAD else "normal")
        if _event is not None:
            self.update_course_preview()

    def course_source(self):
        course = self.course.get()
        if course == CUSTOM_TRACK:
            return Path(self.run_fields["track"].get().strip()).expanduser().resolve()
        return BUILT_IN_TRACKS.get(course)

    def update_course_preview(self):
        if self.driving.drive is not None:
            return
        source = self.course_source()
        track = None
        if source is not None:
            try:
                width = number(self.run_fields["width"].get(), "賽道寬度", minimum=.001)
                track = Track.from_csv(source, width=width)
            except (OSError, ValueError):
                pass  # Starting the drive reports invalid course settings.
        self.driving.preview_track(track)

    def scalar_page(self, page, group, specs, start=0):
        page.columnconfigure(1, weight=1)
        for row, (key, label) in enumerate(specs, start):
            var = tk.StringVar()
            self.fields[group, key] = (var, label)
            self.entry(page, row, label, var)

    def power_page(self, page):
        tabs = ttk.Notebook(page)
        tabs.pack(fill="both", expand=True)
        power = ttk.Frame(tabs, padding=8)
        aero = ttk.Frame(tabs, padding=8)
        tabs.add(power, text="動力")
        tabs.add(aero, text="空力")
        self.scalar_page(power, "config", POWER)
        row = len(POWER)
        motor_file = tk.StringVar()
        self.source_vars["motor_envelope"] = motor_file
        self.entry(power, row, "馬達曲線", motor_file)
        ttk.Button(power, text="匯入 CSV…", command=self.import_motor).grid(
            row=row, column=2, padx=(3, 0))
        ttk.Label(power, text="電壓包絡用 vdc_V,rpm,T_shaft_Nm。單條曲線用 rpm,T_shaft_Nm 或 speed,torque。"
                  "轉速用 RPM，減速前的軸端扭矩用 N·m。",
                  wraplength=330).grid(row=row + 1, column=0, columnspan=3, sticky="w", pady=(6, 0))
        self.slip_control_fields(power, row + 2, "drive_tcs", "TCS", "完全降扭滑移率 (%)",
                                 "有驅動輪打滑時，共同降低所有驅動輪的扭矩。")
        self.aero_page(aero)

    def import_motor(self):
        var = self.source_vars["motor_envelope"]
        directory = Path(var.get().strip()).expanduser().parent
        selected = filedialog.askopenfilename(parent=self.root, title="匯入馬達扭矩曲線",
                                               initialdir=str(directory) if directory.is_dir() else None,
                                               filetypes=[("馬達曲線 CSV", "*.csv")])
        if not selected:
            return
        try:
            voltage, label = self.fields["config", "dc_voltage"]
            path = Path(selected)
            load_motor_curve(path, number(voltage.get(), label, minimum=1.))
        except (OSError, ValueError) as exc:
            messagebox.showerror("無法匯入馬達曲線", str(exc), parent=self.root)
            return
        var.set(str(path))
        self.status.set(f"已匯入馬達曲線：{path.name}")

    def aero_page(self, page):
        ttk.Label(page, text="姿態空力（LapSimLab）固定啟用").pack(anchor="w", pady=(0, 8))
        ttk.Button(page, text="匯入 LapSimLab 空力 JSON…",
                   command=self.import_aero).pack(anchor="w", pady=(0, 4))
        tabs = ttk.Notebook(page)
        tabs.pack(fill="x")
        for title, specs in (("基準", AERO_BASE), ("姿態係數", AERO_SENSITIVITY), ("作用點", AERO_BALANCE)):
            tab = ttk.Frame(tabs, padding=6)
            tabs.add(tab, text=title)
            self.scalar_page(tab, "aero_coeff", specs)
        ttk.Label(page, text="姿態以無空力的靜態車高為基準，CL 為負時產生下壓力。", wraplength=345).pack(
            anchor="w", pady=(5, 0))

    def import_aero(self):
        path = filedialog.askopenfilename(filetypes=[("LapSimLab 空力設定", "*.json")], parent=self.root)
        if path:
            try:
                coefficients = modal_defaults() | read_aero_coefficients(path)
                number(coefficients["rho"], "空氣密度", minimum=1e-9)
                number(coefficients["area"], "參考面積", minimum=1e-9)
                number(coefficients["front_balance"], "前軸下壓比例", minimum=0, maximum=1)
                for (group, key), (var, _) in self.fields.items():
                    if group == "aero_coeff":
                        var.set(coefficients[key])
            except (OSError, ValueError) as exc:
                messagebox.showerror("無法匯入空力設定", str(exc), parent=self.root)

    def wheel_page(self, page):
        tire_file = tk.StringVar()
        self.source_vars["tire_file"] = tire_file
        tire = ttk.LabelFrame(page, text="輪胎模型", padding=(7, 5))
        tire.grid(row=0, column=0, columnspan=5, sticky="ew", pady=(0, 6))
        tire.columnconfigure(0, weight=1)
        path = ttk.Entry(tire, textvariable=tire_file, width=20)
        path.grid(row=0, column=0, sticky="ew")
        ttk.Button(tire, text="選擇 TIR…", command=lambda: self.choose_file(tire_file, "*.tir")).grid(
            row=0, column=1, padx=(5, 0))
        ttk.Label(tire, text="四輪共用此 TIR。").grid(row=1, column=0, columnspan=2, sticky="w", pady=(3, 0))

        for j, corner in enumerate(CORNERS, 1):
            ttk.Label(page, text=corner).grid(row=1, column=j, pady=4)
            page.columnconfigure(j, weight=1)
        for i, (key, label) in enumerate(WHEELS, 2):
            ttk.Label(page, text=label).grid(row=i, column=0, sticky="w", padx=(0, 5))
            for j, corner in enumerate(CORNERS, 1):
                var = tk.StringVar()
                self.fields[corner, key] = (var, f"{corner} {label}")
                ttk.Entry(page, textvariable=var, width=7).grid(row=i, column=j, sticky="ew", padx=2, pady=3)
        radius = tk.StringVar()
        self.fields["config", "free_radius_m"] = (radius, "輪胎自由半徑 (m)")
        self.entry(page, len(WHEELS) + 2, "輪胎自由半徑 (m)", radius, width=7)
        ttk.Label(page, text="負載半徑由輪荷與垂向剛性計算。滾阻使用 SAE 近似式。",
                  wraplength=350).grid(row=len(WHEELS) + 3, column=0, columnspan=5, sticky="w", pady=(7, 0))

    def brake_page(self, page):
        page.columnconfigure(1, weight=1)
        self.brake_bias = tk.StringVar()
        self.brake_pedal_force = tk.StringVar()
        ttk.Label(page, text="液壓煞車").grid(row=0, column=0, sticky="w", pady=(0, 6))
        self.entry(page, 1, "前軸踏板力分配 (%)", self.brake_bias)
        self.entry(page, 2, "最大踏板力 (N)", self.brake_pedal_force)
        for key, label in (("pedal_ratio", "踏板比"), ("pad_mu", "來令片摩擦係數")):
            var = tk.StringVar()
            self.hydraulic_fields[key] = (var, label, 1., False)
            self.entry(page, len(self.hydraulic_fields) + 2, label, var)
        sizes = ttk.Frame(page)
        sizes.grid(row=5, columnspan=2, sticky="ew", pady=8)
        for i, axle in enumerate(("front", "rear"), 1):
            name = "前軸" if axle == "front" else "後軸"
            sizes.columnconfigure(i, weight=1)
            ttk.Label(sizes, text=name).grid(row=0, column=i, pady=(0, 3))
            for row, (key, label, scale, integer) in enumerate(HYDRAULIC_AXLES, 1):
                if i == 1:
                    ttk.Label(sizes, text=label).grid(row=row, column=0, sticky="w", padx=(0, 5))
                var = tk.StringVar()
                self.hydraulic_fields[f"{axle}_{key}"] = (var, f"{name} {label}", scale, integer)
                ttk.Entry(sizes, textvariable=var, width=8).grid(row=row, column=i, sticky="ew", padx=2, pady=2)
        ttk.Label(page, text="前軸分配是平衡桿的踏板力比例。活塞數填單一車輪卡鉗的總數。",
                  wraplength=380).grid(row=6, columnspan=2, sticky="w")
        self.slip_control_fields(page, 7, "brake_abs", "ABS", "完全釋放滑移率 (%)",
                                 "任一輪達到門檻時，共同降低四輪煞車扭矩。15% 對應前進時的 −0.15。")

    def slip_control_fields(self, page, row, key, name, release_label, hint):
        enabled, start, release = tk.BooleanVar(), tk.StringVar(), tk.StringVar()
        self.slip_fields[key] = (name, enabled, start, release)
        ttk.Separator(page).grid(row=row, columnspan=2, sticky="ew", pady=10)
        ttk.Checkbutton(page, text=f"啟用全車 {name}", variable=enabled).grid(
            row=row + 1, columnspan=2, sticky="w")
        self.entry(page, row + 2, "介入滑移率 (%)", start)
        self.entry(page, row + 3, release_label, release)
        ttk.Label(page, text=f"{hint} 修改後重新試駕。", wraplength=330).grid(
            row=row + 4, columnspan=2, sticky="w", pady=(5, 0))

    def geometry_page(self, page):
        page.columnconfigure(1, weight=1)
        ttk.Label(page, text="Roll Center 與 Anti 傳力固定啟用").grid(
            row=0, column=0, columnspan=2, sticky="w", pady=(0, 7))
        for row, (key, label, _) in enumerate(GEOMETRY, 1):
            var = tk.StringVar()
            self.geometry_fields[key] = var
            item = self.entry(page, row, label, var)
            item.configure(style="Compact.TEntry")
            self.geometry_entries[key] = item
        ttk.Separator(page).grid(row=7, column=0, columnspan=2, sticky="ew", pady=8)
        ttk.Label(page, text="Camber Gain (°／25 mm 壓縮)").grid(row=8, column=0, columnspan=2, sticky="w")
        wheels = ttk.Frame(page)
        wheels.grid(row=9, column=0, columnspan=2, sticky="ew")
        for i, corner in enumerate(CORNERS):
            wheels.columnconfigure(i, weight=1)
            ttk.Label(wheels, text=corner).grid(row=0, column=i)
            var = tk.StringVar()
            self.gain_fields[corner] = var
            item = ttk.Entry(wheels, textvariable=var, width=7, style="Compact.TEntry")
            item.grid(row=1, column=i, padx=3, pady=2, sticky="ew")
            self.gain_entries.append(item)
        ttk.Label(page, text="負值代表輪跳壓縮時輪頂往車內傾。靜態外傾可在「四輪」調整。",
                  wraplength=385).grid(row=10, column=0, columnspan=2, sticky="w", pady=(5, 0))
        self.geometry_status = tk.StringVar()
        ttk.Button(page, text="曲線／曲面 CSV…", command=self.geometry_import_dialog).grid(
            row=11, column=0, sticky="w", pady=(8, 0))
        ttk.Label(page, textvariable=self.geometry_status, wraplength=180).grid(
            row=11, column=1, sticky="w", padx=6, pady=(8, 0))

    def refresh_geometry_tables(self):
        for key, widget in self.geometry_entries.items():
            kind = "roll_center" if key.startswith("h_rc") else "anti"
            table = self.geometry_tables.get(kind)
            widget.configure(state="disabled" if table and not table.get("relative", False) else "normal")
        for widget in self.gain_entries:
            widget.configure(state="disabled" if "camber" in self.geometry_tables else "normal")
        names = "、".join(TITLES[kind] for kind in TITLES if kind in self.geometry_tables)
        self.geometry_status.set(names or "使用固定值／線性 Gain")

    def geometry_import_dialog(self):
        dialog = tk.Toplevel(self.root)
        dialog.title("懸吊幾何查表")
        dialog.transient(self.root)
        dialog.grab_set()
        panel = ttk.Frame(dialog, padding=14)
        panel.pack(fill="both", expand=True)
        panel.columnconfigure(1, weight=1)
        kind_var = tk.StringVar(value=TITLES["roll_center"])
        form = tk.StringVar()
        output_mode = tk.StringVar(value="絕對值")
        source = tk.StringVar()
        example = tk.StringVar()
        explanation = tk.StringVar()
        ttk.Label(panel, text="幾何項目").grid(row=0, column=0, sticky="w", padx=(0, 7))
        kinds = ttk.Combobox(panel, values=list(TITLES.values()), textvariable=kind_var, state="readonly")
        kinds.grid(row=0, column=1, sticky="ew")
        ttk.Label(panel, text="範本查表軸").grid(row=1, column=0, sticky="w", padx=(0, 7))
        forms = ttk.Combobox(panel, textvariable=form, state="readonly")
        forms.grid(row=1, column=1, sticky="ew")
        ttk.Label(panel, text="範本輸出").grid(row=2, column=0, sticky="w", padx=(0, 7))
        output_modes = ttk.Combobox(panel, textvariable=output_mode, values=("絕對值", "相對變化量"), state="readonly")
        output_modes.grid(row=2, column=1, sticky="ew")

        def kind():
            return next(key for key, title in TITLES.items() if title == kind_var.get())

        def relative_template():
            return kind() in DELTA_OUTPUTS and output_mode.get() == "相對變化量"

        def show(*_):
            key = kind()
            options = [", ".join(axes) for axes in AXES[key]]
            forms.configure(values=options)
            if form.get() not in options:
                form.set(options[0])
            if key in DELTA_OUTPUTS:
                output_modes.configure(state="readonly")
                if output_mode.get() not in ("絕對值", "相對變化量"):
                    output_mode.set("絕對值")
            else:
                output_mode.set("角度變化量")
                output_modes.configure(state="disabled")
            columns = DELTA_OUTPUTS[key] if relative_template() else OUTPUTS[key]
            example.set(form.get() + ", " + ", ".join(columns))
            row = self.geometry_tables.get(key)
            source.set(f"作用中：{row.get('source_name', '已儲存表格')} · {len(row['rows'])} 列"
                       + (" · 相對變化量" if row.get("relative") else "")
                       if row else "目前沒有匯入此項目的表格")
            if key in ("camber", "bump_steer"):
                output = ("四輪相對靜態外傾的變化量，向外為正。" if key == "camber" else
                          "四輪相對名義舵角的修正量，向左為正。")
                explanation.set(output + " 輪跳用 mm，壓縮為正。steer_deg 用各輪 Ackermann 名義舵角，"
                                "front_steer_deg 用前軸等效舵角。舵角均向左為正。")
            else:
                explanation.set("行程用 mm，壓縮為正。travel_mm 用各軸平均輪跳。"
                                "roll_deg 正值表示車身左側抬高。steer_deg 用前軸等效舵角，向左為正。"
                                "相對變化量會加到頁面設定的基準值。")

        for row, var in ((3, source), (4, explanation), (5, example)):
            ttk.Label(panel, textvariable=var, wraplength=530, justify="left").grid(
                row=row, column=0, columnspan=2, sticky="w", pady=(8, 0))
        ttk.Label(panel, text="第一列為欄名。雙軸資料須填滿矩形網格，不可留空或重複座標。超出表格使用邊界值。",
                  wraplength=530).grid(row=6, column=0, columnspan=2, sticky="w", pady=8)
        actions = ttk.Frame(panel)
        actions.grid(row=7, column=0, columnspan=2, sticky="ew")

        def load():
            path = filedialog.askopenfilename(parent=dialog, filetypes=[("幾何 CSV", "*.csv")])
            if path:
                try:
                    self.geometry_tables[kind()] = read_table(path, kind())
                except (OSError, ValueError) as error:
                    messagebox.showerror("無法匯入幾何", str(error), parent=dialog)
                    return
                self.refresh_geometry_tables()
                show()

        def clear():
            self.geometry_tables.pop(kind(), None)
            self.refresh_geometry_tables()
            show()

        def template():
            path = filedialog.asksaveasfilename(parent=dialog, defaultextension=".csv",
                                                initialfile=kind() + "_template.csv", filetypes=[("CSV", "*.csv")])
            if path:
                try:
                    write_template(path, kind(), tuple(form.get().split(", ")), relative=relative_template())
                except OSError as error:
                    messagebox.showerror("無法儲存範本", str(error), parent=dialog)

        for label, command in (("匯入 CSV", load), ("儲存範本", template), ("移除此項查表", clear)):
            ttk.Button(actions, text=label, command=command).pack(side="left", padx=(0, 4))
        ttk.Button(actions, text="完成", command=dialog.destroy).pack(side="right")
        kinds.bind("<<ComboboxSelected>>", show)
        forms.bind("<<ComboboxSelected>>", show)
        output_modes.bind("<<ComboboxSelected>>", show)
        show()

    def choose_file(self, var, pattern):
        directory = Path(var.get().strip()).expanduser().parent
        path = filedialog.askopenfilename(parent=self.root, initialdir=str(directory) if directory.is_dir() else None,
                                          filetypes=[(pattern, pattern), ("所有檔案", "*.*")])
        if path:
            var.set(path)

    def choose_track(self):
        self.choose_file(self.run_fields["track"], "*.csv")
        self.update_course_preview()

    def open_profile(self):
        path = filedialog.askopenfilename(filetypes=[("車輛設定", "*.json")])
        if path:
            self.load_profile(path)

    def load_profile(self, path):
        try:
            self.profile = Profile.load(path)
            self.fill_profile()
        except (OSError, ValueError, KeyError, TypeError) as exc:
            messagebox.showerror("無法載入設定", str(exc), parent=self.root)

    def fill_profile(self):
        profile = self.profile
        label = profile.path.parent.name if profile.path.name == "vehicle.json" else profile.path.stem
        self.profile_label.set(f"{label}  ·  {profile.suspension['name']}")
        for (group, key), (var, _) in self.fields.items():
            if group == "config":
                value = profile.vehicle[key]
            elif group == "aero_coeff":
                value = profile.vehicle["aero"]["coefficients"][key]
            elif group == "vehicle":
                value = profile.suspension["vehicle"][key]
            elif key in ("mu", "k", "c"):
                value = profile.suspension["tires"][group][key]
            else:
                value = profile.vehicle[key][CORNERS.index(group)]
            var.set(value)
        for key, var in self.source_vars.items():
            var.set(profile.vehicle[key])
        self.brake_bias.set(profile.vehicle["front_brake_bias"] * 100.)
        self.brake_pedal_force.set(profile.vehicle["max_pedal_force_n"])
        for key, (_, enabled, start, release) in self.slip_fields.items():
            settings = profile.vehicle[key]
            enabled.set(settings["enabled"])
            start.set(settings["start_slip"] * 100.)
            release.set(settings["release_slip"] * 100.)
        for key, (var, _, scale, integer) in self.hydraulic_fields.items():
            value = profile.vehicle["hydraulic_brake"][key]
            var.set(value if integer else value * scale)
        geometry = profile.vehicle.get("suspension_geometry", {})
        for key, _, scale in GEOMETRY:
            self.geometry_fields[key].set(profile.suspension["vehicle"][key] * scale)
        gains = geometry.get("camber_gain_deg_per_25mm", [0.] * 4)
        for corner, gain in zip(CORNERS, gains):
            self.gain_fields[corner].set(gain)
        self.geometry_tables = deepcopy(geometry.get("tables", {}))
        self.refresh_geometry_tables()
        self.suspension_editor.fill(profile.suspension["channels"])

    def capture(self):
        snapshot = deepcopy(self.profile)
        snapshot.suspension["channels"] = self.suspension_editor.capture()
        aero = snapshot.vehicle["aero"]
        aero.update(model="modal", enabled=True)
        for (group, key), (var, label) in self.fields.items():
            value = number(var.get(), label)
            if group == "config":
                snapshot.vehicle[key] = value
            elif group == "aero_coeff":
                aero["coefficients"][key] = value
            elif group == "vehicle":
                snapshot.suspension["vehicle"][key] = value
            elif key in ("mu", "k", "c"):
                snapshot.suspension["tires"][group][key] = value
            else:
                snapshot.vehicle[key][CORNERS.index(group)] = value
        for key, var in self.source_vars.items():
            path = Path(var.get().strip()).expanduser().resolve()
            if not path.is_file():
                raise ValueError(f"找不到資料檔：{path}")
            snapshot.vehicle[key] = str(path)
        snapshot.vehicle["front_brake_bias"] = number(self.brake_bias.get(), "前軸踏板力分配", minimum=0., maximum=100.) / 100.
        snapshot.vehicle["max_pedal_force_n"] = number(self.brake_pedal_force.get(), "最大踏板力", minimum=0.)
        for key, (name, enabled, start, release) in self.slip_fields.items():
            snapshot.vehicle[key] = {
                "enabled": enabled.get(),
                "start_slip": number(start.get(), f"{name} 介入滑移率") / 100.,
                "release_slip": number(release.get(), f"{name} 完全降扭滑移率") / 100.,
            }
            slip_control_settings(snapshot.vehicle, key)
        for key, (var, label, scale, integer) in self.hydraulic_fields.items():
            minimum = 1. if integer or scale == 1000. else (.001 if key == "pedal_ratio" else 0.)
            value = number(var.get(), label, minimum=minimum, integer=integer)
            snapshot.vehicle["hydraulic_brake"][key] = value if integer else value / scale
        for key, label, scale in GEOMETRY:
            kind = "roll_center" if key.startswith("h_rc") else "anti"
            table = self.geometry_tables.get(kind)
            if not table or table.get("relative", False):
                snapshot.suspension["vehicle"][key] = number(self.geometry_fields[key].get(), label) / scale
        geometry = snapshot.vehicle.setdefault("suspension_geometry", {})
        geometry.update(
            load_transfer_enabled=True,
            tables=deepcopy(self.geometry_tables),
        )
        if "camber" not in self.geometry_tables:
            geometry["camber_gain_deg_per_25mm"] = [
                number(self.gain_fields[corner].get(), f"{corner} Camber Gain", minimum=-30., maximum=30.)
                for corner in CORNERS
            ]
        return snapshot

    def save_profile(self):
        parent = filedialog.askdirectory(title="選擇新設定資料夾的存放位置", initialdir=LAB)
        if parent:
            try:
                profile = self.capture()
                path = profile.save(Path(parent) / datetime.now().strftime("LP03_%Y%m%d_%H%M%S_%f"))
                self.profile = Profile.load(path)
                self.fill_profile()
                self.status.set(f"已儲存設定：{path}")
            except (OSError, ValueError, KeyError, TypeError) as exc:
                messagebox.showerror("無法儲存設定", str(exc), parent=self.root)

    def prepare_drive(self):
        course = self.course.get()
        values = {key: var.get() for key, var in self.run_fields.items()}
        speed = number(values["initial"], "起步車速", minimum=0.) / 3.6
        step = number(values["step"], "積分步長", minimum=.0001, maximum=.02)
        response_times = {
            key: number(values[key], label, minimum=0.)
            for key, label in (("throttle_response_s", "油門反應時間"), ("brake_response_s", "煞車反應時間"),
                               ("steer_response_s", "轉向反應時間"))
        }
        source = self.course_source()
        width = number(values["width"], "賽道寬度", minimum=.001) if source is not None else DEFAULT_TRACK_WIDTH_M
        profile = self.capture()
        snapshot = TemporaryDirectory(prefix="vehicle14dof-drive-")
        try:
            folder = Path(snapshot.name)
            config = profile.save(folder / "inputs")
            track = None
            centerline = np.empty((0, 2))
            metadata = {"mode": "manual", "course": course, "initial_speed_mps": speed,
                        "integration_step_s": step, "vehicle_config": "inputs/vehicle.json",
                        "suspension_config": "inputs/suspension.json", **response_times}
            if source is not None:
                track_file = folder / "inputs" / "track" / source.name
                track_file.parent.mkdir()
                copy2(source, track_file)
                track = Track.from_csv(track_file, width=width)
                centerline = np.vstack((track.xy, track.xy[0]))
                metadata.update(track_csv=track_file.relative_to(folder).as_posix(), track_width_m=width)
            vehicle = Vehicle14DOF(config)
            drive = ManualDrive(vehicle, track=track, initial_speed=speed, step=step, **response_times)
            geometry = DrivingGeometry.build(np.column_stack((vehicle.wheel_x, vehicle.wheel_y)), vehicle.radius,
                                             vehicle.height, centerline, width)
        except (OSError, TypeError, ValueError, KeyError, RuntimeError):
            snapshot.cleanup()
            raise
        if self.drive_snapshot is not None:
            self.drive_snapshot.cleanup()
        self.drive_snapshot, self.drive_metadata = snapshot, metadata
        return drive, geometry, course

    def save_drive(self, drive):
        parent = RESULTS / "manual"
        folder = parent / datetime.now().strftime("run_%Y%m%d_%H%M%S_%f")
        try:
            parent.mkdir(parents=True, exist_ok=True)
            with TemporaryDirectory(prefix=".drive-", dir=parent) as staging:
                staged = Path(staging) / "run"
                copytree(self.drive_snapshot.name, staged)
                write_csv(staged / "telemetry.csv", drive.rows)
                write_csv(staged / "telemetry_summary.csv", [{"manual_duration_s": drive.time, **self.drive_metadata}])
                staged.rename(folder)
        except (OSError, TypeError, ValueError, KeyError) as error:
            messagebox.showerror("無法儲存遙測", str(error), parent=self.root)
            return
        self.status.set(f"已儲存試駕遙測　{folder.relative_to(LAB)}")

    def close(self):
        self.driving.close()
        if self.drive_snapshot is not None:
            self.drive_snapshot.cleanup()
        self.root.destroy()


def main(config_path=None):
    root = tk.Tk()
    Workbench(root, config_path)
    root.mainloop()


if __name__ == "__main__":
    main()
