#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
=============================================================================
MINI CNC PLOTTER STUDIO - GIAO DIỆN ĐIỀU KHIỂN & CHUYỂN ẢNH SANG G-CODE
=============================================================================
Tính năng:
  - Hỗ trợ mọi ảnh (Logo, Tranh nét/Cartoon, Ảnh người thật nhiều màu)
  - Xem song song Ảnh gốc & Ảnh demo đường vẽ trực tiếp trên vùng máy (38x38 mm)
  - Hiển thị kích thước ảnh thực tế (mm), % diện tích máy chiếm dụng, số nét, ước tính thời gian
  - Chỉnh trực tiếp ngưỡng, lọc nét nhỏ, độ đơn giản, kích thước, vị trí X/Y, xoay/lật
  - Kết nối STM32 qua cổng COM, Jog thủ công, Test vuông, Vẽ trực tiếp & Dừng khẩn cấp
=============================================================================
"""

import os
import sys
import time
import threading
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

import cv2
import numpy as np
from PIL import Image, ImageTk
import serial
import serial.tools.list_ports

from image_to_gcode import (
    Config,
    imread_unicode,
    process_image_pipeline,
    save_gcode,
)
from gcode_sender import send_line_and_wait_ok


if getattr(sys, "frozen", False):
    APP_DIR = os.path.dirname(sys.executable)
else:
    APP_DIR = os.path.dirname(os.path.abspath(__file__))


MODE_LABELS = {
    "Logo / Hình khối (1 nét)": "logo",
    "Tranh nét / Cartoon": "lineart",
    "Chân dung phác thảo (XDoG)": "xdog",
    "Gạch bóng chân dung (Hatching)": "hatching",
    "Ảnh nhiều màu (Canny)": "photo",
}
LABEL_FROM_MODE = {v: k for k, v in MODE_LABELS.items()}


def format_duration(seconds):
    sec = max(0, int(round(seconds)))
    m, s = divmod(sec, 60)
    if m > 0:
        return f"{m} phút {s:02d} giây"
    return f"{s} giây"


class CNCPlotterApp:
    def __init__(self, root):
        self.root = root
        self.root.title("Mini CNC Plotter Studio — STM32 (38 × 38 mm)")
        self.root.geometry("1240x790")
        self.root.minsize(1020, 680)

        # Trạng thái ảnh & kết quả xử lý
        self.image_path = None
        self.raw_bgr = None
        self.pipeline_res = None
        self.rotate_deg = 0
        self.flip_h = False
        self.centered_mode = True
        self._debounce_id = None
        self._updating_sliders = False
        self._orig_photo_ref = None

        # Trạng thái Serial / Vẽ
        self.ser = None
        self.serial_lock = threading.Lock()
        self.is_streaming = False
        self.stop_event = threading.Event()
        self.pen_pos_mm = None

        # Biến điều khiển UI
        self.var_filename = tk.StringVar(value="Chưa chọn ảnh")
        self.var_mode_label = tk.StringVar(value=LABEL_FROM_MODE["logo"])
        self.var_detail = tk.IntVar(value=127)         # logo: threshold 20..235 | lineart/photo: detail 10..100
        self.var_detail_caption = tk.StringVar(value="Ngưỡng đen/trắng: 127")
        self.var_min_len = tk.IntVar(value=14)
        self.var_epsilon = tk.DoubleVar(value=1.2)

        self.var_bed_w = tk.StringVar(value="38.0")
        self.var_bed_h = tk.StringVar(value="38.0")
        self.var_draw_size = tk.DoubleVar(value=34.0)
        self.var_offset_x = tk.DoubleVar(value=2.0)
        self.var_offset_y = tk.DoubleVar(value=2.0)
        self.var_draw_border = tk.BooleanVar(value=True)
        self.var_show_travel = tk.BooleanVar(value=True)

        self.var_port = tk.StringVar()
        self.var_conn_status = tk.StringVar(value="● Chưa kết nối")
        self.var_stream_status = tk.StringVar(value="Sẵn sàng")

        self.var_stat_line1 = tk.StringVar(value="Hãy chọn một bức ảnh để xem demo kích thước trên vùng vẽ máy.")
        self.var_stat_line2 = tk.StringVar(value="")
        self.var_stat_advice = tk.StringVar(value="")

        self._setup_styles()
        self._build_ui()
        self._refresh_ports()
        self._autoload_sample()

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _setup_styles(self):
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except Exception:
            pass
        style.configure("TLabelframe.Label", font=("Segoe UI", 9, "bold"), foreground="#1e293b")
        style.configure("TButton", font=("Segoe UI", 9), padding=4)
        style.configure("Primary.TButton", font=("Segoe UI", 9, "bold"))
        style.configure("Danger.TButton", font=("Segoe UI", 9, "bold"), foreground="#b91c1c")

    # =========================================================================
    # XÂY DỰNG GIAO DIỆN
    # =========================================================================
    def _build_ui(self):
        main_pane = ttk.Frame(self.root, padding=8)
        main_pane.pack(fill=tk.BOTH, expand=True)
        main_pane.columnconfigure(0, weight=0)
        main_pane.columnconfigure(1, weight=1)
        main_pane.rowconfigure(0, weight=1)

        # --- CỘT TRÁI: ĐIỀU KHIỂN ---
        left_col = ttk.Frame(main_pane, width=370)
        left_col.grid(row=0, column=0, sticky="ns", padx=(0, 8))
        left_col.grid_propagate(False)

        self._build_image_controls(left_col)
        self._build_bed_controls(left_col)
        self._build_machine_controls(left_col)

        # --- CỘT PHẢI: PREVIEW & THỐNG KÊ ---
        right_col = ttk.Frame(main_pane)
        right_col.grid(row=0, column=1, sticky="nsew")
        right_col.rowconfigure(0, weight=1)
        right_col.rowconfigure(1, weight=0)
        right_col.columnconfigure(0, weight=1)

        preview_row = ttk.Frame(right_col)
        preview_row.grid(row=0, column=0, sticky="nsew")
        preview_row.columnconfigure(0, weight=2)
        preview_row.columnconfigure(1, weight=3)
        preview_row.rowconfigure(0, weight=1)

        # Khung ảnh gốc
        orig_frame = ttk.LabelFrame(preview_row, text="1. Ảnh gốc", padding=6)
        orig_frame.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        orig_frame.rowconfigure(0, weight=1)
        orig_frame.columnconfigure(0, weight=1)
        self.canvas_orig = tk.Canvas(orig_frame, bg="#f1f5f9", highlightthickness=0)
        self.canvas_orig.grid(row=0, column=0, sticky="nsew")
        self.canvas_orig.bind("<Configure>", lambda e: self._render_orig_canvas())

        # Khung demo vùng máy
        demo_frame = ttk.LabelFrame(preview_row, text="2. Demo đường vẽ trên tổng vùng máy", padding=6)
        demo_frame.grid(row=0, column=1, sticky="nsew")
        demo_frame.rowconfigure(0, weight=1)
        demo_frame.columnconfigure(0, weight=1)
        self.canvas_demo = tk.Canvas(demo_frame, bg="#e2e8f0", highlightthickness=0)
        self.canvas_demo.grid(row=0, column=0, sticky="nsew")
        self.canvas_demo.bind("<Configure>", lambda e: self._render_demo_canvas())

        # Khung thông số bên dưới
        stat_frame = ttk.LabelFrame(right_col, text="Thông số kích thước & Bản vẽ", padding=8)
        stat_frame.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        ttk.Label(stat_frame, textvariable=self.var_stat_line1, font=("Segoe UI", 10, "bold"),
                  foreground="#0f172a").pack(anchor="w")
        ttk.Label(stat_frame, textvariable=self.var_stat_line2, font=("Segoe UI", 9),
                  foreground="#334155").pack(anchor="w", pady=(2, 0))
        self.lbl_advice = ttk.Label(stat_frame, textvariable=self.var_stat_advice,
                                    font=("Segoe UI", 9, "bold"), foreground="#15803d")
        self.lbl_advice.pack(anchor="w", pady=(3, 0))

    def _build_image_controls(self, parent):
        frm = ttk.LabelFrame(parent, text="1. Ảnh & Chế độ xử lý", padding=8)
        frm.pack(fill=tk.X, pady=(0, 6))

        top = ttk.Frame(frm)
        top.pack(fill=tk.X)
        ttk.Button(top, text="📂 Chọn ảnh...", command=self._choose_image,
                   style="Primary.TButton").pack(side=tk.LEFT)
        ttk.Label(top, textvariable=self.var_filename, foreground="#475569",
                  width=26, anchor="w").pack(side=tk.LEFT, padx=(8, 0), fill=tk.X, expand=True)

        # Chế độ xử lý
        row_m = ttk.Frame(frm)
        row_m.pack(fill=tk.X, pady=(6, 2))
        ttk.Label(row_m, text="Chế độ:").pack(side=tk.LEFT)
        self.cb_mode = ttk.Combobox(
            row_m,
            textvariable=self.var_mode_label,
            values=list(MODE_LABELS.keys()),
            state="readonly",
            width=26,
        )
        self.cb_mode.pack(side=tk.RIGHT, fill=tk.X, expand=True, padx=(8, 0))
        self.cb_mode.bind("<<ComboboxSelected>>", self._on_mode_change)

        # Xoay / Lật
        row_t = ttk.Frame(frm)
        row_t.pack(fill=tk.X, pady=(4, 4))
        ttk.Button(row_t, text="↻ Xoay 90°", command=self._rotate_90).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 3))
        ttk.Button(row_t, text="⇄ Lật ngang", command=self._toggle_flip).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=3)
        ttk.Button(row_t, text="↺ Gốc", command=self._reset_transform).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(3, 0))

        # Thanh trượt Ngưỡng / Độ chi tiết
        ttk.Label(frm, textvariable=self.var_detail_caption).pack(anchor="w")
        self.scale_detail = tk.Scale(
            frm, from_=20, to=235, orient=tk.HORIZONTAL, showvalue=False,
            variable=self.var_detail, command=self._on_detail_slide,
            highlightthickness=0, bd=1, sliderlength=16,
        )
        self.scale_detail.pack(fill=tk.X)

        # Thanh trượt Lọc nét nhỏ
        self.lbl_min_len = ttk.Label(frm, text=f"Lọc nét nhỏ: {self.var_min_len.get()} px")
        self.lbl_min_len.pack(anchor="w", pady=(3, 0))
        tk.Scale(
            frm, from_=4, to=60, orient=tk.HORIZONTAL, showvalue=False,
            variable=self.var_min_len, command=self._on_param_slide,
            highlightthickness=0, bd=1, sliderlength=16,
        ).pack(fill=tk.X)

        # Thanh trượt Epsilon / Độ đậm vùng tối
        self.lbl_eps = ttk.Label(frm, text=f"Độ đơn giản nét (Epsilon): {self.var_epsilon.get():.1f}")
        self.lbl_eps.pack(anchor="w", pady=(3, 0))
        self.scale_eps = tk.Scale(
            frm, from_=0.5, to=4.0, resolution=0.1, orient=tk.HORIZONTAL, showvalue=False,
            variable=self.var_epsilon, command=self._on_param_slide,
            highlightthickness=0, bd=1, sliderlength=16,
        )
        self.scale_eps.pack(fill=tk.X)

    def _build_bed_controls(self, parent):
        frm = ttk.LabelFrame(parent, text="2. Kích thước & Vị trí trên vùng máy", padding=8)
        frm.pack(fill=tk.X, pady=(0, 6))

        row_b = ttk.Frame(frm)
        row_b.pack(fill=tk.X)
        ttk.Label(row_b, text="Khổ máy X:").pack(side=tk.LEFT)
        e_w = ttk.Entry(row_b, textvariable=self.var_bed_w, width=5)
        e_w.pack(side=tk.LEFT, padx=(3, 6))
        ttk.Label(row_b, text="Y:").pack(side=tk.LEFT)
        e_h = ttk.Entry(row_b, textvariable=self.var_bed_h, width=5)
        e_h.pack(side=tk.LEFT, padx=(3, 4))
        ttk.Label(row_b, text="mm").pack(side=tk.LEFT)
        ttk.Button(row_b, text="Áp dụng", width=8, command=self._apply_bed_size).pack(side=tk.RIGHT)
        e_w.bind("<Return>", lambda e: self._apply_bed_size())
        e_h.bind("<Return>", lambda e: self._apply_bed_size())

        self.lbl_draw_size = ttk.Label(frm, text=f"Cạnh vẽ tối đa: {self.var_draw_size.get():.1f} mm")
        self.lbl_draw_size.pack(anchor="w", pady=(5, 0))
        self.scale_draw_size = tk.Scale(
            frm, from_=8.0, to=38.0, resolution=0.5, orient=tk.HORIZONTAL, showvalue=False,
            variable=self.var_draw_size, command=self._on_size_slide,
            highlightthickness=0, bd=1, sliderlength=16,
        )
        self.scale_draw_size.pack(fill=tk.X)

        row_pos_hdr = ttk.Frame(frm)
        row_pos_hdr.pack(fill=tk.X, pady=(3, 0))
        self.lbl_pos = ttk.Label(row_pos_hdr, text="Vị trí (X, Y): 0.0, 0.0 mm")
        self.lbl_pos.pack(side=tk.LEFT)
        ttk.Button(row_pos_hdr, text="🎯 Căn giữa", command=self._center_drawing).pack(side=tk.RIGHT)

        row_xy = ttk.Frame(frm)
        row_xy.pack(fill=tk.X)
        ttk.Label(row_xy, text="X:").pack(side=tk.LEFT)
        self.scale_off_x = tk.Scale(
            row_xy, from_=0.0, to=30.0, resolution=0.5, orient=tk.HORIZONTAL, showvalue=False,
            variable=self.var_offset_x, command=self._on_offset_slide,
            highlightthickness=0, bd=1, sliderlength=14,
        )
        self.scale_off_x.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(2, 6))

        ttk.Label(row_xy, text="Y:").pack(side=tk.LEFT)
        self.scale_off_y = tk.Scale(
            row_xy, from_=0.0, to=30.0, resolution=0.5, orient=tk.HORIZONTAL, showvalue=False,
            variable=self.var_offset_y, command=self._on_offset_slide,
            highlightthickness=0, bd=1, sliderlength=14,
        )
        self.scale_off_y.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(2, 0))

        ttk.Checkbutton(
            frm, text="Vẽ khung bao vuông vùng máy trước khi vẽ",
            variable=self.var_draw_border, command=self._run_pipeline_now,
        ).pack(anchor="w", pady=(3, 0))

        ttk.Checkbutton(
            frm, text="Hiện đường di chuyển nhấc bút (G0)",
            variable=self.var_show_travel, command=self._render_demo_canvas,
        ).pack(anchor="w", pady=(1, 0))

    def _build_machine_controls(self, parent):
        frm = ttk.LabelFrame(parent, text="3. Kết nối & Điều khiển STM32", padding=8)
        frm.pack(fill=tk.BOTH, expand=True)

        row_p = ttk.Frame(frm)
        row_p.pack(fill=tk.X)
        self.cb_port = ttk.Combobox(row_p, textvariable=self.var_port, state="readonly", width=16)
        self.cb_port.pack(side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Button(row_p, text="🔄", width=3, command=self._refresh_ports).pack(side=tk.LEFT, padx=3)
        self.btn_connect = ttk.Button(row_p, text="Kết nối", width=9, command=self._toggle_connect)
        self.btn_connect.pack(side=tk.LEFT)

        self.lbl_conn = ttk.Label(frm, textvariable=self.var_conn_status, foreground="#64748b",
                                  font=("Segoe UI", 8, "bold"))
        self.lbl_conn.pack(anchor="w", pady=(3, 4))

        # Nút Jog nhanh
        jog_grid = ttk.Frame(frm)
        jog_grid.pack(fill=tk.X)
        for c in range(3):
            jog_grid.columnconfigure(c, weight=1)

        jog_buttons = [
            ("⬆ Nhấc bút", lambda: self._send_quick_cmds(["G0 Z5.0"])),
            ("⬇ Hạ bút", lambda: self._send_quick_cmds(["G1 Z0.0"])),
            ("📍 Đặt gốc (0,0)", lambda: self._send_quick_cmds(["G92 X0 Y0"])),
            ("🏠 Về gốc (0,0)", lambda: self._send_quick_cmds(["G0 Z5.0", "G0 X0 Y0"])),
            ("⬜ Test vuông", self._run_square_test),
            ("🔌 Tắt motor", lambda: self._send_quick_cmds(["M18"])),
        ]
        for idx, (txt, cmd_fn) in enumerate(jog_buttons):
            r, c = divmod(idx, 3)
            ttk.Button(jog_grid, text=txt, command=cmd_fn).grid(row=r, column=c, sticky="ew", padx=2, pady=2)

        # Nút Lưu & Vẽ
        act_row = ttk.Frame(frm)
        act_row.pack(fill=tk.X, pady=(6, 4))
        ttk.Button(act_row, text="💾 Lưu G-code", command=self._save_gcode_dialog).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3)
        )
        self.btn_draw = ttk.Button(act_row, text="▶ BẮT ĐẦU VẼ", style="Primary.TButton",
                                   command=self._start_streaming)
        self.btn_draw.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=3)

        self.btn_stop = ttk.Button(frm, text="⛔ DỪNG KHẨN CẤP (NHẤC BÚT & VỀ GỐC)",
                                   style="Danger.TButton", command=self._emergency_stop,
                                   state=tk.DISABLED)
        self.btn_stop.pack(fill=tk.X, pady=(0, 4))

        self.progress = ttk.Progressbar(frm, mode="determinate", maximum=100)
        self.progress.pack(fill=tk.X)
        ttk.Label(frm, textvariable=self.var_stream_status, font=("Segoe UI", 8),
                  foreground="#334155").pack(anchor="w", pady=(2, 0))

    # =========================================================================
    # XỬ LÝ ẢNH & CẬP NHẬT PREVIEW
    # =========================================================================
    def _autoload_sample(self):
        for rel in ("images/image1.png", "images/image2.jpg", "images/image.jpg"):
            candidate = os.path.join(APP_DIR, rel)
            if os.path.exists(candidate):
                self._load_image_file(candidate, auto_mode=True)
                return

    def _choose_image(self):
        init_dir = os.path.join(APP_DIR, "images")
        if not os.path.isdir(init_dir):
            init_dir = APP_DIR
        path = filedialog.askopenfilename(
            title="Chọn ảnh để chuyển sang G-code",
            initialdir=init_dir,
            filetypes=[
                ("Ảnh hỗ trợ", "*.png *.jpg *.jpeg *.bmp *.webp"),
                ("Tất cả tệp", "*.*"),
            ],
        )
        if path:
            self._load_image_file(path, auto_mode=True)

    def _load_image_file(self, path, auto_mode=False):
        try:
            bgr = imread_unicode(path)
        except Exception as e:
            messagebox.showerror("Lỗi đọc ảnh", f"Không thể mở ảnh:\n{e}")
            return

        self.image_path = path
        self.raw_bgr = bgr
        self.rotate_deg = 0
        self.flip_h = False
        self.centered_mode = True

        h, w = bgr.shape[:2]
        name = os.path.basename(path)
        self.var_filename.set(f"{name} ({w}×{h})")

        if auto_mode:
            suggested = self._suggest_mode(bgr, path)
            self.var_mode_label.set(LABEL_FROM_MODE[suggested])
            self._configure_detail_slider(suggested, reset_default=True)

        self._run_pipeline_now()

    def _suggest_mode(self, bgr, path):
        ext = os.path.splitext(path)[1].lower()
        # Nếu ít màu bão hòa và nền tương đối phẳng -> logo
        hsv = cv2.cvtColor(cv2.resize(bgr, (160, 160)), cv2.COLOR_BGR2HSV)
        mean_sat = float(np.mean(hsv[:, :, 1]))
        std_val = float(np.std(hsv[:, :, 2]))
        if mean_sat < 25 and ext == ".png":
            return "logo"
        if mean_sat < 22 and std_val > 75:
            return "logo"
        # Nếu ảnh chụp có nhiều dải chuyển sắc liên tục -> hatching/xdog, ngược lại lineart
        gray = cv2.cvtColor(cv2.resize(bgr, (160, 160)), cv2.COLOR_BGR2GRAY)
        hist = cv2.calcHist([gray], [0], None, [16], [0, 256]).flatten()
        active_bins = int(np.sum(hist > (160 * 160 * 0.015)))
        return "hatching" if active_bins >= 11 and mean_sat >= 20 else "lineart"

    def _get_mode(self):
        return MODE_LABELS.get(self.var_mode_label.get(), "lineart")

    def _configure_detail_slider(self, mode, reset_default=True):
        self._updating_sliders = True
        try:
            if mode == "logo":
                self.scale_detail.config(from_=20, to=235)
                self.scale_eps.config(from_=0.5, to=4.0)
                if reset_default:
                    self.var_detail.set(127)
                    self.var_min_len.set(14)
                    self.var_epsilon.set(1.2)
                self.var_detail_caption.set(f"Ngưỡng đen/trắng: {self.var_detail.get()}")
                self.lbl_min_len.config(text=f"Lọc nét nhỏ: {self.var_min_len.get()} px")
                self.lbl_eps.config(text=f"Độ đơn giản nét (Epsilon): {self.var_epsilon.get():.1f}")
            elif mode == "hatching":
                self.scale_detail.config(from_=10, to=100)
                self.scale_eps.config(from_=0.5, to=2.5)
                if reset_default:
                    self.var_detail.set(55)
                    self.var_min_len.set(10)
                    self.var_epsilon.set(1.0)
                self.var_detail_caption.set(f"Mật độ gạch bóng: {self.var_detail.get()}%")
                self.lbl_min_len.config(text=f"Lọc nét ngắn: {self.var_min_len.get()} px")
                self.lbl_eps.config(text=f"Độ đậm vùng tối: {self.var_epsilon.get():.1f}")
            elif mode == "xdog":
                self.scale_detail.config(from_=10, to=100)
                self.scale_eps.config(from_=0.5, to=4.0)
                if reset_default:
                    self.var_detail.set(55)
                    self.var_min_len.set(14)
                    self.var_epsilon.set(1.1)
                self.var_detail_caption.set(f"Độ chi tiết nét (XDoG): {self.var_detail.get()}%")
                self.lbl_min_len.config(text=f"Lọc nét nhỏ: {self.var_min_len.get()} px")
                self.lbl_eps.config(text=f"Độ đơn giản nét (Epsilon): {self.var_epsilon.get():.1f}")
            else:
                self.scale_detail.config(from_=10, to=100)
                self.scale_eps.config(from_=0.5, to=4.0)
                if reset_default:
                    self.var_detail.set(65 if mode == "lineart" else 55)
                    self.var_min_len.set(14)
                    self.var_epsilon.set(1.2)
                self.var_detail_caption.set(f"Độ chi tiết cạnh: {self.var_detail.get()}%")
                self.lbl_min_len.config(text=f"Lọc nét nhỏ: {self.var_min_len.get()} px")
                self.lbl_eps.config(text=f"Độ đơn giản nét (Epsilon): {self.var_epsilon.get():.1f}")
        finally:
            self._updating_sliders = False

    def _on_mode_change(self, _event=None):
        mode = self._get_mode()
        self._configure_detail_slider(mode, reset_default=True)
        self._schedule_pipeline(delay_ms=50)

    def _on_detail_slide(self, _val=None):
        if self._updating_sliders:
            return
        mode = self._get_mode()
        v = self.var_detail.get()
        if mode == "logo":
            self.var_detail_caption.set(f"Ngưỡng đen/trắng: {v}")
        elif mode == "hatching":
            self.var_detail_caption.set(f"Mật độ gạch bóng: {v}%")
        elif mode == "xdog":
            self.var_detail_caption.set(f"Độ chi tiết nét (XDoG): {v}%")
        else:
            self.var_detail_caption.set(f"Độ chi tiết cạnh: {v}%")
        self._schedule_pipeline(180)

    def _on_param_slide(self, _val=None):
        if self._updating_sliders:
            return
        mode = self._get_mode()
        if mode == "hatching":
            self.lbl_min_len.config(text=f"Lọc nét ngắn: {self.var_min_len.get()} px")
            self.lbl_eps.config(text=f"Độ đậm vùng tối: {self.var_epsilon.get():.1f}")
        else:
            self.lbl_min_len.config(text=f"Lọc nét nhỏ: {self.var_min_len.get()} px")
            self.lbl_eps.config(text=f"Độ đơn giản nét (Epsilon): {self.var_epsilon.get():.1f}")
        self._schedule_pipeline(180)

    def _on_size_slide(self, _val=None):
        if self._updating_sliders:
            return
        self.lbl_draw_size.config(text=f"Cạnh vẽ tối đa: {self.var_draw_size.get():.1f} mm")
        self._schedule_pipeline(120)

    def _on_offset_slide(self, _val=None):
        if self._updating_sliders:
            return
        self.centered_mode = False
        self._schedule_pipeline(80)

    def _center_drawing(self):
        self.centered_mode = True
        self._run_pipeline_now()

    def _rotate_90(self):
        self.rotate_deg = (self.rotate_deg + 90) % 360
        self._run_pipeline_now()

    def _toggle_flip(self):
        self.flip_h = not self.flip_h
        self._run_pipeline_now()

    def _reset_transform(self):
        self.rotate_deg = 0
        self.flip_h = False
        self.centered_mode = True
        self._run_pipeline_now()

    def _get_bed_dims(self):
        try:
            bw = max(10.0, min(300.0, float(self.var_bed_w.get())))
        except ValueError:
            bw = 38.0
        try:
            bh = max(10.0, min(300.0, float(self.var_bed_h.get())))
        except ValueError:
            bh = 38.0
        return bw, bh

    def _apply_bed_size(self):
        bw, bh = self._get_bed_dims()
        self.var_bed_w.set(f"{bw:.1f}")
        self.var_bed_h.set(f"{bh:.1f}")
        max_side = min(bw, bh)
        self._updating_sliders = True
        try:
            self.scale_draw_size.config(from_=5.0, to=max_side)
            if self.var_draw_size.get() > max_side:
                self.var_draw_size.set(max_side)
                self.lbl_draw_size.config(text=f"Cạnh vẽ tối đa: {max_side:.1f} mm")
        finally:
            self._updating_sliders = False
        self._run_pipeline_now()

    def _schedule_pipeline(self, delay_ms=180):
        if self._debounce_id is not None:
            self.root.after_cancel(self._debounce_id)
        self._debounce_id = self.root.after(delay_ms, self._run_pipeline_now)

    def _run_pipeline_now(self):
        self._debounce_id = None
        if self.raw_bgr is None:
            return

        mode = self._get_mode()
        detail = self.var_detail.get()
        if mode == "logo":
            threshold = detail
            canny_low, canny_high = 50, 150
            approx_eps = self.var_epsilon.get()
            darkness = 1.0
        elif mode == "hatching":
            threshold = 127
            canny_low, canny_high = 50, 150
            approx_eps = 1.2
            darkness = self.var_epsilon.get()
        else:
            threshold = 127
            # detail 10..100 -> canny_low 115..15
            canny_low = max(12, int(round(126 - detail * 1.12)))
            canny_high = max(canny_low + 25, int(round(canny_low * 2.7)))
            approx_eps = self.var_epsilon.get()
            darkness = 1.0

        bed_w, bed_h = self._get_bed_dims()
        draw_max = min(self.var_draw_size.get(), min(bed_w, bed_h))
        off_x = None if self.centered_mode else self.var_offset_x.get()
        off_y = None if self.centered_mode else self.var_offset_y.get()

        try:
            res = process_image_pipeline(
                image_path=self.image_path,
                img_bgr=self.raw_bgr,
                mode=mode,
                bed_w=bed_w,
                bed_h=bed_h,
                draw_max_mm=draw_max,
                offset_x_mm=off_x,
                offset_y_mm=off_y,
                threshold=threshold,
                canny_low=canny_low,
                canny_high=canny_high,
                min_length=self.var_min_len.get(),
                approx_epsilon=approx_eps,
                merge_distance=Config.MERGE_DISTANCE,
                detail=detail,
                darkness=darkness,
                rotate_deg=self.rotate_deg,
                flip_h=self.flip_h,
                save_debug=False,
                draw_border=self.var_draw_border.get(),
            )
        except Exception as e:
            self.var_stat_advice.set(f"❌ Lỗi xử lý ảnh: {e}")
            self.lbl_advice.config(foreground="#b91c1c")
            return

        self.pipeline_res = res
        st = res["stats"]

        # Cập nhật giới hạn & giá trị thanh trượt vị trí
        self._updating_sliders = True
        try:
            max_ox = max(0.0, round(bed_w - st["draw_w"], 1))
            max_oy = max(0.0, round(bed_h - st["draw_h"], 1))
            self.scale_off_x.config(from_=0.0, to=max(0.5, max_ox))
            self.scale_off_y.config(from_=0.0, to=max(0.5, max_oy))
            self.var_offset_x.set(round(st["offset_x"], 1))
            self.var_offset_y.set(round(st["offset_y"], 1))
            self.lbl_pos.config(text=f"Vị trí (X, Y): {st['offset_x']:.1f}, {st['offset_y']:.1f} mm")
        finally:
            self._updating_sliders = False

        # Cập nhật bảng thống kê
        self.var_stat_line1.set(
            f"Kích thước ảnh vẽ: {st['draw_w']:.1f} × {st['draw_h']:.1f} mm   |   "
            f"Tổng vùng máy: {st['bed_w']:.0f} × {st['bed_h']:.0f} mm   |   "
            f"Chiếm {st['area_pct']:.1f}% diện tích"
        )
        self.var_stat_line2.set(
            f"Góc dưới-trái: X={st['offset_x']:.1f} mm, Y={st['offset_y']:.1f} mm   |   "
            f"Số nét: {st['num_contours']}   |   Số lệnh G1: {st['num_g1_cmds']}   |   "
            f"Quãng vẽ: {st['draw_dist_mm']:.0f} mm   |   Ước tính: ~{format_duration(st['est_time_sec'])}"
        )

        if st["num_contours"] == 0:
            self.var_stat_advice.set("⚠️ Chưa tách được nét nào! Hãy thử đổi Chế độ hoặc giảm 'Lọc nét nhỏ' / chỉnh 'Ngưỡng'.")
            self.lbl_advice.config(foreground="#b45309")
        elif st["num_points"] > 2200:
            self.var_stat_advice.set(
                f"⚠️ Bản vẽ khá dày ({st['num_points']} điểm, ~{format_duration(st['est_time_sec'])}). "
                "Nên giảm 'Độ chi tiết' hoặc tăng 'Lọc nét nhỏ' / 'Epsilon' cho máy DVD vẽ mượt hơn."
            )
            self.lbl_advice.config(foreground="#b45309")
        else:
            self.var_stat_advice.set("✅ Tỷ lệ, vùng vẽ và mật độ nét rất đẹp — sẵn sàng gửi xuống máy!")
            self.lbl_advice.config(foreground="#15803d")

        self._render_orig_canvas()
        self._render_demo_canvas()

    # =========================================================================
    # VẼ CANVAS PREVIEW
    # =========================================================================
    def _render_orig_canvas(self):
        c = self.canvas_orig
        c.delete("all")
        cw, ch = c.winfo_width(), c.winfo_height()
        if cw < 20 or ch < 20:
            return

        if self.pipeline_res is None:
            c.create_text(cw // 2, ch // 2, text="Chưa có ảnh", fill="#64748b", font=("Segoe UI", 10))
            return

        bgr = self.pipeline_res["original_bgr"]
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        ih, iw = rgb.shape[:2]
        pad = 12
        scale = min((cw - 2 * pad) / max(1, iw), (ch - 2 * pad) / max(1, ih))
        nw, nh = max(1, int(iw * scale)), max(1, int(ih * scale))

        pil_img = Image.fromarray(rgb).resize((nw, nh), Image.Resampling.LANCZOS)
        self._orig_photo_ref = ImageTk.PhotoImage(pil_img)
        c.create_image(cw // 2, ch // 2, image=self._orig_photo_ref, anchor=tk.CENTER)

    def _render_demo_canvas(self):
        c = self.canvas_demo
        c.delete("all")
        cw, ch = c.winfo_width(), c.winfo_height()
        if cw < 40 or ch < 40:
            return

        bed_w, bed_h = self._get_bed_dims()
        pad_l, pad_r, pad_t, pad_b = 42, 20, 20, 36
        avail_w = max(20, cw - pad_l - pad_r)
        avail_h = max(20, ch - pad_t - pad_b)
        px_per_mm = min(avail_w / bed_w, avail_h / bed_h)

        bed_px_w = bed_w * px_per_mm
        bed_px_h = bed_h * px_per_mm
        x0 = pad_l + (avail_w - bed_px_w) / 2.0
        y0 = pad_t + (avail_h - bed_px_h) / 2.0
        x1 = x0 + bed_px_w
        y1 = y0 + bed_px_h

        def mm_to_canvas(xm, ym):
            return x0 + xm * px_per_mm, y1 - ym * px_per_mm

        # Nền giấy trắng đại diện cho toàn bộ vùng vẽ của máy (38 x 38 mm)
        c.create_rectangle(x0 + 3, y0 + 3, x1 + 3, y1 + 3, fill="#cbd5e1", outline="")
        c.create_rectangle(x0, y0, x1, y1, fill="#ffffff", outline="#334155", width=2)

        # Lưới chia 5 mm
        step = 5.0 if max(bed_w, bed_h) <= 60 else 10.0
        gx = 0.0
        while gx <= bed_w + 1e-6:
            cx, _ = mm_to_canvas(gx, 0)
            c.create_line(cx, y0, cx, y1, fill="#e2e8f0", width=1)
            c.create_text(cx, y1 + 12, text=f"{gx:g}", fill="#475569", font=("Segoe UI", 8))
            gx += step
        if abs((gx - step) - bed_w) > 0.8:
            cx, _ = mm_to_canvas(bed_w, 0)
            c.create_text(cx, y1 + 12, text=f"{bed_w:g}", fill="#0f172a", font=("Segoe UI", 8, "bold"))

        gy = 0.0
        while gy <= bed_h + 1e-6:
            _, cy = mm_to_canvas(0, gy)
            c.create_line(x0, cy, x1, cy, fill="#e2e8f0", width=1)
            c.create_text(x0 - 16, cy, text=f"{gy:g}", fill="#475569", font=("Segoe UI", 8))
            gy += step
        if abs((gy - step) - bed_h) > 0.8:
            _, cy = mm_to_canvas(0, bed_h)
            c.create_text(x0 - 16, cy, text=f"{bed_h:g}", fill="#0f172a", font=("Segoe UI", 8, "bold"))

        c.create_text((x0 + x1) / 2, y1 + 25, text="Trục X (mm)", fill="#334155", font=("Segoe UI", 8, "bold"))
        c.create_text(x0, y0 - 10, text=f"Vùng máy: {bed_w:g} × {bed_h:g} mm",
                      anchor="w", fill="#334155", font=("Segoe UI", 8, "bold"))

        # Đánh dấu gốc (0, 0)
        hx, hy = mm_to_canvas(0, 0)
        c.create_oval(hx - 4, hy - 4, hx + 4, hy + 4, fill="#16a34a", outline="#ffffff", width=1)
        c.create_text(hx + 8, hy - 8, text="Home (0,0)", anchor="w", fill="#15803d", font=("Segoe UI", 8, "bold"))

        if self.pipeline_res is None:
            c.create_text((x0 + x1) / 2, (y0 + y1) / 2, text="Chưa có dữ liệu ảnh",
                          fill="#94a3b8", font=("Segoe UI", 10))
            return

        st = self.pipeline_res["stats"]
        contours_mm = self.pipeline_res["contours_mm"]
        border_mm = self.pipeline_res.get("border_mm")

        # Nếu bật vẽ khung bao máy -> vẽ khung vuông ngoài (0..bed_w, 0..bed_h) trước
        if border_mm:
            b_flat = []
            for xm, ym in border_mm:
                cx, cy = mm_to_canvas(xm, ym)
                b_flat.extend((cx, cy))
            if len(b_flat) >= 4:
                c.create_line(*b_flat, fill="#1d4ed8", width=2.0, capstyle=tk.ROUND, joinstyle=tk.MITER)

        # Khung bao nét đứt kích thước thực tế của ảnh trên vùng máy
        bx0, by1 = mm_to_canvas(st["offset_x"], st["offset_y"])
        bx1, by0 = mm_to_canvas(st["offset_x"] + st["draw_w"], st["offset_y"] + st["draw_h"])
        c.create_rectangle(bx0, by0, bx1, by1, outline="#3b82f6", dash=(4, 3), width=1)
        c.create_text(
            (bx0 + bx1) / 2, max(y0 + 8, by0 - 8),
            text=f"Ảnh vẽ: {st['draw_w']:.1f} × {st['draw_h']:.1f} mm ({st['area_pct']:.0f}%)",
            fill="#1d4ed8", font=("Segoe UI", 8, "bold"),
        )

        # Đường nhấc bút G0
        if self.var_show_travel.get() and contours_mm:
            prev = (0.0, 0.0)
            for cnt in contours_mm:
                p1x, p1y = mm_to_canvas(*prev)
                p2x, p2y = mm_to_canvas(*cnt[0])
                c.create_line(p1x, p1y, p2x, p2y, fill="#fbbf24", dash=(2, 3), width=1)
                prev = cnt[-1]

        # Đường vẽ G1 (1 nét duy nhất)
        line_w = 1.1 if self._get_mode() == "hatching" else 1.6
        for idx, cnt in enumerate(contours_mm):
            flat = []
            for xm, ym in cnt:
                cx, cy = mm_to_canvas(xm, ym)
                flat.extend((cx, cy))
            if len(flat) >= 4:
                c.create_line(*flat, fill="#1d4ed8", width=line_w, capstyle=tk.ROUND, joinstyle=tk.ROUND)
            if idx == 0:
                sx, sy = mm_to_canvas(*cnt[0])
                c.create_oval(sx - 3, sy - 3, sx + 3, sy + 3, fill="#16a34a", outline="")

        # Chấm đỏ vị trí bút đang chạy thực tế
        if self.pen_pos_mm is not None:
            px, py = mm_to_canvas(*self.pen_pos_mm)
            c.create_oval(px - 5, py - 5, px + 5, py + 5, fill="#dc2626", outline="#ffffff", width=1.5)

    # =========================================================================
    # KẾT NỐI SERIAL & GỬI LỆNH STM32
    # =========================================================================
    def _refresh_ports(self):
        ports = serial.tools.list_ports.comports()
        items = [f"{p.device} — {p.description}" for p in ports]
        self.cb_port["values"] = items
        if not items:
            self.var_port.set("")
            return
        # Ưu tiên chọn sẵn USB Serial Device (STM32) hoặc CH340/CP2102
        preferred = 0
        for i, p in enumerate(ports):
            desc = (p.description or "").upper()
            if "USB SERIAL" in desc or "STM" in desc or "CH340" in desc or "CP210" in desc:
                preferred = i
                break
        self.cb_port.current(preferred)

    def _selected_com_device(self):
        val = self.var_port.get().strip()
        if not val:
            return None
        return val.split(" — ")[0].strip()

    def _toggle_connect(self):
        if self.ser is not None and self.ser.is_open:
            if self.is_streaming:
                messagebox.showwarning("Đang vẽ", "Hãy bấm DỪNG KHẨN CẤP trước khi ngắt kết nối.")
                return
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            self.btn_connect.config(text="Kết nối")
            self.var_conn_status.set("● Đã ngắt kết nối")
            self.lbl_conn.config(foreground="#64748b")
            return

        port = self._selected_com_device()
        if not port:
            messagebox.showwarning("Thiếu cổng COM", "Không tìm thấy cổng COM nào! Hãy cắm cáp USB STM32 và bấm 🔄.")
            return

        self.btn_connect.config(state=tk.DISABLED)
        self.var_conn_status.set(f"● Đang kết nối {port}...")
        self.lbl_conn.config(foreground="#b45309")

        def worker():
            try:
                s = serial.Serial(port, 115200, timeout=10)
                time.sleep(1.5)
                s.reset_input_buffer()
                s.write(b"\r\n")
                time.sleep(0.2)
                s.reset_input_buffer()
            except Exception as e:
                self.root.after(0, lambda err=e: self._on_connect_fail(port, err))
                return
            self.root.after(0, lambda: self._on_connect_ok(port, s))

        threading.Thread(target=worker, daemon=True).start()

    def _on_connect_ok(self, port, ser_obj):
        self.ser = ser_obj
        self.btn_connect.config(state=tk.NORMAL, text="Ngắt")
        self.var_conn_status.set(f"● Đã kết nối {port} (115200)")
        self.lbl_conn.config(foreground="#15803d")

    def _on_connect_fail(self, port, err):
        self.btn_connect.config(state=tk.NORMAL, text="Kết nối")
        self.var_conn_status.set(f"● Lỗi mở {port}")
        self.lbl_conn.config(foreground="#b91c1c")
        messagebox.showerror("Lỗi kết nối Serial", f"Không thể mở {port}:\n{err}")

    def _ensure_connected(self):
        if self.ser is None or not self.ser.is_open:
            messagebox.showwarning("Chưa kết nối STM32", "Vui lòng chọn cổng COM (ví dụ COM19) và bấm 'Kết nối' trước.")
            return False
        if self.is_streaming:
            messagebox.showinfo("Đang bận", "Máy đang thực hiện bản vẽ, vui lòng đợi xong hoặc bấm DỪNG.")
            return False
        return True

    def _send_quick_cmds(self, cmds):
        if not self._ensure_connected():
            return

        def worker():
            with self.serial_lock:
                for cmd in cmds:
                    ok = send_line_and_wait_ok(self.ser, cmd, timeout_sec=15)
                    if not ok:
                        self.root.after(0, lambda c=cmd: self.var_stream_status.set(f"⚠️ Timeout khi gửi: {c}"))
                        return
            self.root.after(0, lambda: self.var_stream_status.set(f"✓ Đã chạy: {' ; '.join(cmds)}"))

        self.var_stream_status.set(f"Đang gửi: {' ; '.join(cmds)}...")
        threading.Thread(target=worker, daemon=True).start()

    def _run_square_test(self):
        cmds = [
            "G21", "G90", "G0 Z5.0", "G0 X5 Y5",
            "G1 Z0.0", "G1 X15 Y5", "G1 X15 Y15", "G1 X5 Y15", "G1 X5 Y5",
            "G0 Z5.0", "G0 X0 Y0", "M18",
        ]
        self._send_quick_cmds(cmds)

    def _save_gcode_dialog(self):
        if not self.pipeline_res or not self.pipeline_res["contours_mm"]:
            messagebox.showwarning("Chưa có dữ liệu", "Chưa có nét vẽ nào để lưu G-code!")
            return
        out_dir = os.path.join(APP_DIR, "output")
        os.makedirs(out_dir, exist_ok=True)
        base = os.path.splitext(os.path.basename(self.image_path or "drawing"))[0]
        save_path = filedialog.asksaveasfilename(
            title="Lưu file G-code",
            initialdir=out_dir,
            initialfile=f"{base}.gcode",
            defaultextension=".gcode",
            filetypes=[("G-code files", "*.gcode *.nc"), ("All files", "*.*")],
        )
        if save_path:
            save_gcode(self.pipeline_res["gcode_lines"], save_path)
            messagebox.showinfo("Đã lưu", f"Đã lưu G-code tại:\n{save_path}")

    def _start_streaming(self):
        if not self.pipeline_res or not self.pipeline_res["contours_mm"]:
            messagebox.showwarning("Chưa có dữ liệu", "Hãy chọn ảnh và đảm bảo có ít nhất 1 nét vẽ trước khi chạy!")
            return
        if not self._ensure_connected():
            return

        cmd_lines = [
            l.strip() for l in self.pipeline_res["gcode_lines"]
            if l.strip() and not l.strip().startswith(";")
        ]
        if not cmd_lines:
            return

        self.is_streaming = True
        self.stop_event.clear()
        self.btn_draw.config(state=tk.DISABLED)
        self.btn_stop.config(state=tk.NORMAL)
        self.progress["value"] = 0

        def worker():
            total = len(cmd_lines)
            t_start = time.time()
            cur_x, cur_y = 0.0, 0.0
            aborted = False

            with self.serial_lock:
                for idx, line in enumerate(cmd_lines, start=1):
                    if self.stop_event.is_set():
                        aborted = True
                        break

                    ok = send_line_and_wait_ok(self.ser, line, timeout_sec=45)
                    if not ok:
                        self.root.after(0, lambda l=line: self._on_stream_finish(False, f"Timeout tại lệnh: {l}"))
                        return

                    # Cập nhật tọa độ bút từ dòng lệnh
                    for tok in line.split():
                        if tok.startswith("X"):
                            try:
                                cur_x = float(tok[1:])
                            except ValueError:
                                pass
                        elif tok.startswith("Y"):
                            try:
                                cur_y = float(tok[1:])
                            except ValueError:
                                pass

                    pct = (idx / total) * 100.0
                    elapsed = time.time() - t_start
                    eta = (elapsed / idx) * (total - idx)
                    msg = f"Đang vẽ: {pct:.1f}% ({idx}/{total}) | Còn lại: {format_duration(eta)} | {line}"
                    self.root.after(0, lambda p=pct, m=msg, px=cur_x, py=cur_y: self._update_stream_ui(p, m, (px, py)))

                if aborted:
                    for safe_cmd in ("G0 Z5.0", "G0 X0 Y0", "M18"):
                        try:
                            send_line_and_wait_ok(self.ser, safe_cmd, timeout_sec=5)
                        except Exception:
                            pass
                    self.root.after(0, lambda: self._on_stream_finish(False, "Đã dừng khẩn cấp — đã nhấc bút, về (0,0) & tắt motor."))
                else:
                    total_t = time.time() - t_start
                    self.root.after(0, lambda dt=total_t: self._on_stream_finish(True, f"🎉 Hoàn thành bản vẽ trong {format_duration(dt)}!"))

        threading.Thread(target=worker, daemon=True).start()

    def _update_stream_ui(self, pct, msg, pos_mm):
        self.progress["value"] = pct
        self.var_stream_status.set(msg)
        self.pen_pos_mm = pos_mm
        self._render_demo_canvas()

    def _on_stream_finish(self, success, msg):
        self.is_streaming = False
        self.pen_pos_mm = None
        self.btn_draw.config(state=tk.NORMAL)
        self.btn_stop.config(state=tk.DISABLED)
        if success:
            self.progress["value"] = 100
        self.var_stream_status.set(msg)
        self._render_demo_canvas()

    def _emergency_stop(self):
        if self.is_streaming:
            self.stop_event.set()
            self.var_stream_status.set("Đang dừng khẩn cấp...")

    def _on_close(self):
        self.stop_event.set()
        if self.ser is not None and self.ser.is_open:
            try:
                if not self.is_streaming:
                    self.ser.write(b"M18\n")
                self.ser.close()
            except Exception:
                pass
        self.root.destroy()


def main():
    root = tk.Tk()
    CNCPlotterApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
