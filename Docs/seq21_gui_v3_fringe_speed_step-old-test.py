#!/usr/bin/env python3
"""
seq21_gui.py - Modern GUI with Live 2D Pattern Designer for the XX3D-013 projector.

Matches seq21_cli.py packet framing and serial pacing:
  burn : select 0x00, 21 cards -> slots 0x00-0x14 (with throw-away prime -> 0x14),
         select 0x00                              (24 packets; overwrites slots 0x00-0x14)
  play : 54 80 07 00 <frames> 15 00 00 00 <XOR>  (10-byte frame, runs the 21 cards ONCE)
         For speeds slower than 1.0 s/card, steps slots via 54 80 01 <slot> ...
  LED  : 54 80 08 <01 on / 00 off> 00 00 00 00 00 <XOR>

Run:  python seq21_gui.py        (needs: pip install pyserial)
"""
import math
import os
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

DEFAULT_BARS = (0.25, 0.5, 0.75)
DEFAULT_V_WIDTHS = (220, 200, 180, 160, 140, 120, 100, 80, 60, 40, 20)
DEFAULT_H_WIDTHS = (123, 111, 99, 87, 75, 63, 51, 39, 27, 15)

COUNT = 21
FACTORY_2D_SLOTS = tuple(range(0x15, 0x20))  # 0x15..0x1F
LOG_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "seq21_gui_log.txt")

SPEED_OPTIONS = [
    ("1 frame  (8.3 ms / card)", 1, 1 / 120),
    ("2 frames  (16.7 ms / card)", 2, 2 / 120),
    ("3 frames  (25.0 ms / card)", 3, 3 / 120),
    ("4 frames  (33.3 ms / card)", 4, 4 / 120),
    ("5 frames  (41.7 ms / card)", 5, 5 / 120),
    ("6 frames  (50.0 ms / card)", 6, 6 / 120),
    ("8 frames  (66.7 ms / card)", 8, 8 / 120),
    ("10 frames  (83.3 ms / card)", 10, 10 / 120),
    ("12 frames  (0.10 s / card)", 12, 12 / 120),
    ("15 frames  (0.125 s / card)", 15, 15 / 120),
    ("20 frames  (0.167 s / card)", 20, 20 / 120),
    ("24 frames  (0.20 s / card)", 24, 24 / 120),
    ("30 frames  (0.25 s / card)", 30, 30 / 120),
    ("40 frames  (0.33 s / card)", 40, 40 / 120),
    ("60 frames  (0.50 s / card)", 60, 60 / 120),
    ("120 frames  (1.00 s / card)", 120, 1.0),
    ("Slow: 1.5 s / card", None, 1.5),
    ("Slow: 2.0 s / card", None, 2.0),
    ("Slow: 3.0 s / card", None, 3.0),
    ("Slow: 5.0 s / card", None, 5.0),
    ("Slow: 10.0 s / card", None, 10.0),
]
DEFAULT_SPEED_IDX = 12  # 30 frames (0.25 s / card)


# ---------- protocol & pattern math ----------
def xor(bs):
    c = 0
    for b in bs:
        c ^= b
    return c


def frame(cmd, d0=0, d1=0, d2=0, extra=False):
    """54 80 cmd d0..d5 XOR (10 bytes). extra=True inserts one more 00 before the XOR (11 bytes)."""
    body = bytes([0x54, 0x80, cmd, d0, d1, d2, 0, 0, 0]) + (b"\x00" if extra else b"")
    return body + bytes([xor(body)])


def lines_pattern(n, fractions, width, lo=0x00, hi=0xFF):
    b = bytearray([lo]) * n
    half = width // 2
    for fr in fractions:
        c = int(round(fr * (n - 1)))
        for i in range(c - half, c - half + width):
            if 0 <= i < n:
                b[i] = hi
    return bytes(b)


def evenly_spaced_bars(n, count, width):
    if count <= 0:
        return bytes([0x00]) * n
    fractions = [(i + 0.5) / count for i in range(count)]
    return lines_pattern(n, fractions, width)


def sine_pattern(n, cycles):
    if cycles <= 0:
        return bytes([0x80]) * n
    return bytes(
        int(round(127.5 * (1.0 + math.sin(2.0 * math.pi * cycles * i / n))))
        for i in range(n)
    )


# ---------- phase-shift fringe set (vertical stripes, 1280-sample profile) ----------
FRINGE_LO = 25    # vendor example cosine card runs 0x19 .. 0xE5
FRINGE_HI = 229


def fringe_card_profile(cycles, step, steps, lo=FRINGE_LO, hi=FRINGE_HI, n=1280):
    """I_k(x) = mid + amp*cos(2*pi*cycles*x/n + 2*pi*k/steps): `cycles` fringes across n pixels, shifted by k/steps of a period."""
    mid = (hi + lo) / 2.0
    amp = (hi - lo) / 2.0
    return bytes(
        int(round(mid + amp * math.cos(2.0 * math.pi * cycles * i / n + 2.0 * math.pi * step / steps)))
        for i in range(n)
    )


def fringe_set(coarse, medium, fine, refs=True, lo=FRINGE_LO, hi=FRINGE_HI):
    """[(label, 1280-byte profile)] in display order: [white, black,] coarse steps, medium steps, fine steps.
    Each of coarse/medium/fine is (fringes_across_1280px, phase_steps)."""
    cards = []
    if refs:
        cards.append(("white ref", bytes([255]) * 1280))
        cards.append(("black ref", bytes([0]) * 1280))
    for name, (cyc, st) in (("coarse", coarse), ("medium", medium), ("fine", fine)):
        for k in range(st):
            cards.append((f"{name} {cyc} fringes step {k + 1}/{st}", fringe_card_profile(cyc, k, st, lo, hi)))
    return cards


def burn_steps_fringe(hold, cards):
    """[(label, packet, wait_seconds)] writing the cards to slots 0x00.. in order (vertical cards only)."""
    steps = [("stop first: select 0x00", frame(0x01, 0), 0.3)]
    for slot, (label, data) in enumerate(cards):
        steps.append((f"{label} slot 0x{slot:02X}", card_packet("vertical", slot, data), hold))
    steps.append(("select 0x00", frame(0x01, 0), 0.3))
    return steps


def build_2d_profiles(mode, cols, rows, v_width, h_width):
    """Generate (v_1280_bytes, h_720_bytes) for the chosen 2D superposition pattern."""
    if mode == "2D Dot / Square Grid":
        return evenly_spaced_bars(1280, cols, v_width), evenly_spaced_bars(720, rows, h_width)
    elif mode == "2D Checkerboard Mesh":
        vw = max(2, int(round(1280 / max(1, cols) * 0.5)))
        hw = max(2, int(round(720 / max(1, rows) * 0.5)))
        return evenly_spaced_bars(1280, cols, vw), evenly_spaced_bars(720, rows, hw)
    elif mode == "2D Sine Fringe Mesh":
        return sine_pattern(1280, cols), sine_pattern(720, rows)
    else:  # 2D Center Crosshair
        return lines_pattern(1280, (0.5,), v_width), lines_pattern(720, (0.5,), h_width)


def card_packet(orient, slot, data):
    if orient == "vertical":
        assert len(data) == 1280
        return bytes([0x54, 0x80, 0x09, slot, 0xFF, 0xFF, 0xFF]) + data
    assert len(data) == 720
    return bytes([0x54, 0x80, 0x09, slot, 0xFF, 0xFF, 0xFF, 0x00, 0x01, 0x02]) + data + b"\xFF" * 557


def hexs(b):
    return " ".join(f"{x:02X}" for x in b)


def card_defs(v_widths=DEFAULT_V_WIDTHS, h_widths=DEFAULT_H_WIDTHS, interleave=False):
    v_list = [(f"V{i + 1}", "vertical", w) for i, w in enumerate(v_widths)]
    h_list = [(f"H{i + 1}", "horizontal", w) for i, w in enumerate(h_widths)]
    ordered = []
    if interleave:
        for i in range(max(len(v_list), len(h_list))):
            if i < len(v_list):
                ordered.append(v_list[i])
            if i < len(h_list):
                ordered.append(h_list[i])
    else:
        ordered = v_list + h_list
    return [(name, orient, slot, w) for slot, (name, orient, w) in enumerate(ordered)]


def burn_steps_1d(hold, bars=DEFAULT_BARS, v_widths=DEFAULT_V_WIDTHS, h_widths=DEFAULT_H_WIDTHS, interleave=False):
    """[(label, packet, wait_seconds)] for 1D width-sweep burn."""
    cards = card_defs(v_widths, h_widths, interleave=interleave)
    first_h = next(i for i, c in enumerate(cards) if c[1] == "horizontal")
    cards_with_prime = (
        cards[:first_h]
        + [("prime (throw-away)", "horizontal", 0x14, h_widths[0])]
        + cards[first_h:]
    )

    steps = [("stop first: select 0x00", frame(0x01, 0), 0.3)]
    for name, orient, slot, w in cards_with_prime:
        n = 1280 if orient == "vertical" else 720
        pkt = card_packet(orient, slot, lines_pattern(n, bars, w))
        label = name if name.startswith("prime") else f"{name} w={w}px slot 0x{slot:02X}"
        steps.append((label, pkt, hold))
    steps.append(("select 0x00", frame(0x01, 0), 0.3))
    return steps


def burn_steps_2d(hold, v_data, h_data, desc="2D"):
    """[(label, packet, wait_seconds)] interleaving 11 V and 10 H cards across slots 0x00-0x14."""
    v_list = [(f"V{i + 1}", "vertical", v_data) for i in range(11)]
    h_list = [(f"H{i + 1}", "horizontal", h_data) for i in range(10)]
    ordered = []
    for i in range(11):
        ordered.append(v_list[i])
        if i < 10:
            ordered.append(h_list[i])

    slotted = [(name, orient, slot, data) for slot, (name, orient, data) in enumerate(ordered)]
    first_h = next(i for i, c in enumerate(slotted) if c[1] == "horizontal")
    cards_with_prime = (
        slotted[:first_h]
        + [("prime (throw-away)", "horizontal", 0x14, h_data)]
        + slotted[first_h:]
    )

    steps = [("stop first: select 0x00", frame(0x01, 0), 0.3)]
    for name, orient, slot, data in cards_with_prime:
        pkt = card_packet(orient, slot, data)
        label = name if name.startswith("prime") else f"{name} ({desc}) slot 0x{slot:02X}"
        steps.append((label, pkt, hold))
    steps.append(("select 0x00", frame(0x01, 0), 0.3))
    return steps


def list_ports():
    """[(device, description, hwid)] of the COM ports pyserial can see."""
    try:
        from serial.tools import list_ports
        return [(p.device, p.description or "", (p.hwid or "")) for p in list_ports.comports()]
    except Exception:
        return []


# ---------- GUI ----------
class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("XX3D-013 Pattern Controller & 2D Designer")
        self.geometry("900x780")
        self.minsize(800, 680)

        self.q = queue.Queue()
        self.cancel = threading.Event()
        self.busy = False
        self.poll_job = None
        self.closing = False
        self.step_index = 0
        self.fringe_step_index = 0
        self.fringe_step_labels = []
        self.port_info = {}
        self.preview_img = None

        self._setup_theme()
        self._build_ui()

        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.refresh_ports(first=True)
        self.show_rate()
        self.update_2d_preview()

    def _setup_theme(self):
        self.colors = {
            "bg": "#F1F5F9",
            "card": "#FFFFFF",
            "border": "#CBD5E1",
            "text": "#0F172A",
            "muted": "#64748B",
            "primary": "#2563EB",
            "primary_hover": "#1D4ED8",
            "secondary": "#E2E8F0",
            "secondary_hover": "#CBD5E1",
            "danger": "#DC2626",
            "danger_hover": "#B91C1C",
            "log_bg": "#0F172A",
            "log_fg": "#E2E8F0",
        }
        self.configure(bg=self.colors["bg"])

        style = ttk.Style(self)
        style.theme_use("clam")

        base_font = ("Segoe UI", 9)
        bold_font = ("Segoe UI", 9, "bold")
        title_font = ("Segoe UI", 12, "bold")
        section_font = ("Segoe UI", 9, "bold")

        style.configure(".", font=base_font, background=self.colors["card"], foreground=self.colors["text"])
        style.configure("Main.TFrame", background=self.colors["bg"])
        style.configure("Header.TFrame", background=self.colors["bg"])
        style.configure("HeaderTitle.TLabel", font=title_font, background=self.colors["bg"], foreground=self.colors["text"])
        style.configure("HeaderSub.TLabel", font=base_font, background=self.colors["bg"], foreground=self.colors["muted"])

        style.configure(
            "Card.TLabelframe",
            background=self.colors["card"],
            bordercolor=self.colors["border"],
            lightcolor=self.colors["border"],
            darkcolor=self.colors["border"],
            borderwidth=1,
            relief="solid",
        )
        style.configure(
            "Card.TLabelframe.Label",
            font=section_font,
            background=self.colors["card"],
            foreground="#1E293B",
        )

        style.configure("TNotebook", background=self.colors["bg"], borderwidth=0)
        style.configure("TNotebook.Tab", font=bold_font, padding=(12, 5), background="#E2E8F0", foreground="#334155")
        style.map("TNotebook.Tab", background=[("selected", self.colors["card"])], foreground=[("selected", self.colors["primary"])])

        style.configure("TLabel", background=self.colors["card"], foreground=self.colors["text"])
        style.configure("Muted.TLabel", background=self.colors["card"], foreground=self.colors["muted"])
        style.configure("Badge.TLabel", background="#EFF6FF", foreground="#1D4ED8", font=bold_font, padding=(8, 3))
        style.configure("TCheckbutton", background=self.colors["card"], foreground=self.colors["text"])

        style.configure("TEntry", fieldbackground="#F8FAFC", bordercolor=self.colors["border"], padding=4)
        style.configure("TCombobox", fieldbackground="#F8FAFC", bordercolor=self.colors["border"], padding=4)
        style.configure("TSpinbox", fieldbackground="#F8FAFC", bordercolor=self.colors["border"], padding=4)

        style.configure(
            "TButton",
            font=base_font,
            background=self.colors["secondary"],
            foreground=self.colors["text"],
            borderwidth=0,
            padding=(9, 5),
        )
        style.map("TButton", background=[("active", self.colors["secondary_hover"])])

        style.configure(
            "Primary.TButton",
            font=bold_font,
            background=self.colors["primary"],
            foreground="#FFFFFF",
            borderwidth=0,
            padding=(12, 6),
        )
        style.map("Primary.TButton", background=[("active", self.colors["primary_hover"])])

        style.configure(
            "Danger.TButton",
            font=bold_font,
            background=self.colors["danger"],
            foreground="#FFFFFF",
            borderwidth=0,
            padding=(10, 5),
        )
        style.map("Danger.TButton", background=[("active", self.colors["danger_hover"])])

        style.configure(
            "Modern.Horizontal.TProgressbar",
            troughcolor="#E2E8F0",
            background=self.colors["primary"],
            borderwidth=0,
            thickness=6,
        )

    def _build_ui(self):
        root = ttk.Frame(self, style="Main.TFrame", padding=12)
        root.grid(row=0, column=0, sticky="nsew")
        self.rowconfigure(0, weight=1)
        self.columnconfigure(0, weight=1)
        root.columnconfigure(0, weight=1)
        root.columnconfigure(1, weight=1)

        # --- Header ---
        hdr = ttk.Frame(root, style="Header.TFrame")
        hdr.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 8))
        hdr.columnconfigure(0, weight=1)
        ttk.Label(hdr, text="XX3D-013 Pattern Controller & 2D Designer", style="HeaderTitle.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(hdr, text="Interactive 2D superposition preview, 1D sweep burner & speed control", style="HeaderSub.TLabel").grid(row=1, column=0, sticky="w")
        self.status_badge = ttk.Label(hdr, text="READY", style="Badge.TLabel")
        self.status_badge.grid(row=0, column=1, rowspan=2, sticky="e")

        # --- Connection (left) ---
        c = ttk.LabelFrame(root, text="Connection", style="Card.TLabelframe", padding=10)
        c.grid(row=1, column=0, sticky="nsew", padx=(0, 6), pady=4)
        ttk.Label(c, text="Port:").grid(row=0, column=0, sticky="w")
        self.port = ttk.Combobox(c, width=9)
        self.port.grid(row=0, column=1, sticky="w", padx=(4, 4))
        ttk.Button(c, text="Refresh", command=self.refresh_ports).grid(row=0, column=2, sticky="w")
        self.port_desc = ttk.Label(c, text="", style="Muted.TLabel")
        self.port_desc.grid(row=1, column=0, columnspan=4, sticky="w", pady=(4, 8))

        ttk.Label(c, text="Baud:").grid(row=2, column=0, sticky="w")
        self.baud = ttk.Entry(c, width=9)
        self.baud.grid(row=2, column=1, sticky="w", padx=4)
        self.baud.insert(0, "115200")
        ttk.Label(c, text="Write hold (s):").grid(row=2, column=2, sticky="e", padx=(8, 4))
        self.hold = ttk.Entry(c, width=6)
        self.hold.grid(row=2, column=3, sticky="w")
        self.hold.insert(0, "1.0")
        self.port.bind("<<ComboboxSelected>>", self.show_port_desc)
        self.port.bind("<KeyRelease>", self.show_port_desc)

        # --- LED & Card / 2D Factory Preview (right) ---
        r_top = ttk.LabelFrame(root, text="LED, Burned Cards & Factory 2D Slots", style="Card.TLabelframe", padding=10)
        r_top.grid(row=1, column=1, sticky="nsew", padx=(6, 0), pady=4)
        ttk.Button(r_top, text="LED ON", width=9, command=lambda: self.do_led(True)).grid(row=0, column=0, padx=(0, 6))
        ttk.Button(r_top, text="LED OFF", width=9, command=lambda: self.do_led(False)).grid(row=0, column=1, padx=(0, 8))
        self.led11 = tk.BooleanVar(value=False)
        ttk.Checkbutton(r_top, text="11-byte LED", variable=self.led11).grid(row=0, column=2, sticky="w")
        ttk.Button(r_top, text="NO AUTO-OFF", width=13, command=self.do_no_autooff).grid(row=0, column=3, padx=(8, 0))

        # --- Brightness (0-249): slider + typed value ---
        bright_row = ttk.Frame(r_top)
        bright_row.grid(row=3, column=0, columnspan=4, sticky="ew", pady=(10, 0))
        ttk.Label(bright_row, text="Brightness").pack(side="left", padx=(0, 8))
        self.bright_var = tk.StringVar(value="150")
        self.bright_scale = ttk.Scale(bright_row, from_=0, to=249, orient="horizontal", length=200,
                                      command=self.on_bright_slide)
        self.bright_scale.set(150)
        self.bright_scale.pack(side="left", padx=(0, 8))
        self.bright_scale.bind("<ButtonRelease-1>", lambda e: self.do_brightness())
        self.bright_entry = ttk.Entry(bright_row, width=5, textvariable=self.bright_var)
        self.bright_entry.pack(side="left", padx=(0, 6))
        self.bright_entry.bind("<Return>", lambda e: self.do_brightness())
        ttk.Button(bright_row, text="Set", width=6, command=self.do_brightness).pack(side="left")

        self.cards = card_defs()
        self.card_box = ttk.Combobox(
            r_top,
            state="readonly",
            width=20,
            values=[f"{n}  w={w}px  @0x{sl:02X}" for n, o, sl, w in self.cards],
        )
        self.card_box.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(8, 0), padx=(0, 6))
        self.card_box.current(0)
        btn_card = ttk.Frame(r_top)
        btn_card.grid(row=1, column=2, sticky="w", pady=(8, 0))
        ttk.Button(btn_card, text="Show", width=6, command=self.do_show).pack(side="left", padx=(0, 4))
        ttk.Button(btn_card, text="Next", width=6, command=self.do_next).pack(side="left")

        self.factory_box = ttk.Combobox(
            r_top,
            state="readonly",
            width=20,
            values=[f"Factory 2D @0x{sl:02X}" for sl in FACTORY_2D_SLOTS],
        )
        self.factory_box.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(8, 0), padx=(0, 6))
        self.factory_box.current(0)
        btn_fac = ttk.Frame(r_top)
        btn_fac.grid(row=2, column=2, sticky="w", pady=(8, 0))
        ttk.Button(btn_fac, text="Show 2D", width=7, command=self.do_show_factory).pack(side="left", padx=(0, 3))
        ttk.Button(btn_fac, text="Next 2D", width=7, command=self.do_next_factory).pack(side="left", padx=(0, 3))
        ttk.Button(btn_fac, text="Scan 2D", width=7, command=self.do_scan_factory).pack(side="left")

        # --- Pattern Designer Notebook ---
        nb = ttk.Notebook(root)
        nb.grid(row=2, column=0, columnspan=2, sticky="ew", pady=4)

        # Tab 1: 2D Pattern Designer (Live Preview)
        tab2d = ttk.Frame(nb, padding=10)
        nb.add(tab2d, text="  2D Pattern Designer (Live Preview)  ")
        tab2d.columnconfigure(0, weight=1)

        ctrl2d = ttk.Frame(tab2d)
        ctrl2d.grid(row=0, column=0, sticky="nsew", padx=(0, 12))

        ttk.Label(ctrl2d, text="2D Pattern Type:").grid(row=0, column=0, sticky="w")
        self.mode2d = ttk.Combobox(
            ctrl2d,
            state="readonly",
            width=24,
            values=[
                "2D Dot / Square Grid",
                "2D Checkerboard Mesh",
                "2D Sine Fringe Mesh",
                "2D Center Crosshair",
            ],
        )
        self.mode2d.grid(row=0, column=1, columnspan=3, sticky="ew", padx=(6, 0))
        self.mode2d.current(0)
        self.mode2d.bind("<<ComboboxSelected>>", self.update_2d_preview)

        ttk.Label(ctrl2d, text="Columns (V):").grid(row=1, column=0, sticky="w", pady=(8, 0))
        self.cols2d = ttk.Spinbox(ctrl2d, from_=1, to=48, width=6, command=self.update_2d_preview)
        self.cols2d.grid(row=1, column=1, sticky="w", padx=(6, 12), pady=(8, 0))
        self.cols2d.set("10")
        self.cols2d.bind("<KeyRelease>", self.update_2d_preview)

        ttk.Label(ctrl2d, text="Rows (H):").grid(row=1, column=2, sticky="w", pady=(8, 0))
        self.rows2d = ttk.Spinbox(ctrl2d, from_=1, to=36, width=6, command=self.update_2d_preview)
        self.rows2d.grid(row=1, column=3, sticky="w", padx=(6, 0), pady=(8, 0))
        self.rows2d.set("6")
        self.rows2d.bind("<KeyRelease>", self.update_2d_preview)

        ttk.Label(ctrl2d, text="V line width (px):").grid(row=2, column=0, sticky="w", pady=(8, 0))
        self.vw2d = ttk.Spinbox(ctrl2d, from_=1, to=400, width=6, command=self.update_2d_preview)
        self.vw2d.grid(row=2, column=1, sticky="w", padx=(6, 12), pady=(8, 0))
        self.vw2d.set("24")
        self.vw2d.bind("<KeyRelease>", self.update_2d_preview)

        ttk.Label(ctrl2d, text="H line width (px):").grid(row=2, column=2, sticky="w", pady=(8, 0))
        self.hw2d = ttk.Spinbox(ctrl2d, from_=1, to=300, width=6, command=self.update_2d_preview)
        self.hw2d.grid(row=2, column=3, sticky="w", padx=(6, 0), pady=(8, 0))
        self.hw2d.set("16")
        self.hw2d.bind("<KeyRelease>", self.update_2d_preview)

        btn2d = ttk.Frame(ctrl2d)
        btn2d.grid(row=3, column=0, columnspan=4, sticky="w", pady=(12, 0))
        ttk.Button(btn2d, text="Burn & Project 2D (120Hz)", style="Primary.TButton", command=self.do_burn_project_2d).pack(side="left", padx=(0, 6))
        ttk.Button(btn2d, text="Burn 2D Only", command=self.do_burn_only_2d).pack(side="left")

        self.info2d = ttk.Label(
            ctrl2d,
            text="Interleaves V & H across slots 0x00–0x14 for 120 Hz 2D projection.",
            style="Muted.TLabel",
        )
        self.info2d.grid(row=4, column=0, columnspan=4, sticky="w", pady=(6, 0))

        # Live 16:9 Canvas Preview (256x144 representing 1280x720)
        prev_frame = ttk.Frame(tab2d)
        prev_frame.grid(row=0, column=1, sticky="e")
        self.preview_canvas = tk.Canvas(
            prev_frame,
            width=256,
            height=144,
            bg="#000000",
            highlightthickness=1,
            highlightbackground=self.colors["border"],
        )
        self.preview_canvas.pack()
        ttk.Label(prev_frame, text="1280×720 2D Superposition Preview", style="Muted.TLabel").pack(pady=(3, 0))

        # Tab 2: 1D Sweep Editor
        tab1d = ttk.Frame(nb, padding=10)
        nb.add(tab1d, text="  1D Width Sweep Editor  ")
        tab1d.columnconfigure(1, weight=1)

        ttk.Label(tab1d, text="Bar positions (0–1):").grid(row=0, column=0, sticky="w")
        self.bars_entry = ttk.Entry(tab1d)
        self.bars_entry.grid(row=0, column=1, sticky="ew", padx=8)
        self.bars_entry.insert(0, ", ".join(str(x) for x in DEFAULT_BARS))
        ttk.Button(tab1d, text="Reset defaults", command=self.reset_patterns).grid(row=0, column=2)

        ttk.Label(tab1d, text="V1–V11 widths (11 px):").grid(row=1, column=0, sticky="w", pady=(8, 0))
        self.v_entry = ttk.Entry(tab1d)
        self.v_entry.grid(row=1, column=1, columnspan=2, sticky="ew", padx=(8, 0), pady=(8, 0))
        self.v_entry.insert(0, ", ".join(str(x) for x in DEFAULT_V_WIDTHS))

        ttk.Label(tab1d, text="H1–H10 widths (10 px):").grid(row=2, column=0, sticky="w", pady=(8, 0))
        self.h_entry = ttk.Entry(tab1d)
        self.h_entry.grid(row=2, column=1, sticky="ew", padx=(8, 8), pady=(8, 0))
        self.h_entry.insert(0, ", ".join(str(x) for x in DEFAULT_H_WIDTHS))

        self.interleave_vh = tk.BooleanVar(value=False)
        ttk.Checkbutton(
            tab1d,
            text="Interleave V/H order",
            variable=self.interleave_vh,
            command=self.on_interleave_toggle,
        ).grid(row=2, column=2, sticky="w", pady=(8, 0))

        # Tab 3: phase-shift fringe set
        tabf = ttk.Frame(nb, padding=10)
        nb.add(tabf, text="  Phase-Shift Fringe Set  ")
        tabf.columnconfigure(5, weight=1)

        ttk.Label(tabf, text="Vertical sine fringes. Fringes across the 1280 px width x phase steps:").grid(
            row=0, column=0, columnspan=6, sticky="w"
        )
        self.fr_vars = {}
        for r, (key, label, cyc, st) in enumerate(
            (("coarse", "Coarse", "1", "4"), ("medium", "Medium", "8", "4"), ("fine", "Fine", "64", "8")), start=1
        ):
            ttk.Label(tabf, text=f"{label}:").grid(row=r, column=0, sticky="w", pady=(6, 0))
            ce = ttk.Entry(tabf, width=6)
            ce.grid(row=r, column=1, sticky="w", padx=(8, 4), pady=(6, 0))
            ce.insert(0, cyc)
            ttk.Label(tabf, text="fringes x").grid(row=r, column=2, sticky="w", pady=(6, 0))
            se = ttk.Entry(tabf, width=4)
            se.grid(row=r, column=3, sticky="w", padx=(4, 4), pady=(6, 0))
            se.insert(0, st)
            ttk.Label(tabf, text="steps").grid(row=r, column=4, sticky="w", pady=(6, 0))
            ce.bind("<KeyRelease>", self.update_fringe_info)
            se.bind("<KeyRelease>", self.update_fringe_info)
            self.fr_vars[key] = (ce, se)

        ttk.Label(tabf, text="Low / high level (0-255):").grid(row=4, column=0, sticky="w", pady=(8, 0))
        self.fr_lo = ttk.Entry(tabf, width=6)
        self.fr_lo.grid(row=4, column=1, sticky="w", padx=(8, 4), pady=(8, 0))
        self.fr_lo.insert(0, str(FRINGE_LO))
        self.fr_hi = ttk.Entry(tabf, width=6)
        self.fr_hi.grid(row=4, column=2, sticky="w", pady=(8, 0))
        self.fr_hi.insert(0, str(FRINGE_HI))
        self.fr_refs = tk.BooleanVar(value=True)
        ttk.Checkbutton(
            tabf, text="Add full-white + full-black reference cards", variable=self.fr_refs, command=self.update_fringe_info
        ).grid(row=4, column=3, columnspan=3, sticky="w", padx=(8, 0), pady=(8, 0))
        self.fr_lo.bind("<KeyRelease>", self.update_fringe_info)
        self.fr_hi.bind("<KeyRelease>", self.update_fringe_info)

        self.fr_info = ttk.Label(tabf, text="", style="Muted.TLabel")
        self.fr_info.grid(row=5, column=0, columnspan=6, sticky="w", pady=(8, 0))

        fr_actions = ttk.Frame(tabf)
        fr_actions.grid(row=6, column=0, columnspan=6, sticky="w", pady=(10, 0))
        ttk.Button(
            fr_actions, text="Burn Fringes + Start", style="Primary.TButton",
            command=lambda: self.do_fringe(burn=True, play=True),
        ).pack(side="left", padx=(0, 6))
        ttk.Button(fr_actions, text="Burn Fringes", command=lambda: self.do_fringe(burn=True, play=False)).pack(side="left", padx=(0, 6))
        ttk.Button(fr_actions, text="Play Fringes", command=lambda: self.do_fringe(burn=False, play=True)).pack(side="left", padx=(0, 6))
        ttk.Button(fr_actions, text="Stop", style="Danger.TButton", command=self.do_stop).pack(side="left")

        # Fringe-specific playback interval. This is independent of the 1D speed selector.
        fr_speed_row = ttk.Frame(tabf)
        fr_speed_row.grid(row=7, column=0, columnspan=6, sticky="w", pady=(12, 0))
        ttk.Label(fr_speed_row, text="Fringe pattern interval:").pack(side="left", padx=(0, 8))
        self.fr_speed_box = ttk.Combobox(
            fr_speed_row,
            state="readonly",
            width=29,
            values=[opt[0] for opt in SPEED_OPTIONS],
        )
        self.fr_speed_box.pack(side="left", padx=(0, 8))
        self.fr_speed_box.current(14)  # 0.50 s per pattern: conservative starting point for camera capture
        self.fr_speed_info = ttk.Label(fr_speed_row, text="", style="Muted.TLabel")
        self.fr_speed_info.pack(side="left")
        self.fr_speed_box.bind("<<ComboboxSelected>>", self.show_fringe_rate)
        self.show_fringe_rate()

        # Manual one-pattern-at-a-time inspection controls.
        fr_step = ttk.Frame(tabf)
        fr_step.grid(row=8, column=0, columnspan=6, sticky="w", pady=(8, 0))
        ttk.Label(fr_step, text="Manual inspection:").pack(side="left", padx=(0, 8))
        ttk.Button(fr_step, text="Previous pattern", command=lambda: self.do_fringe_step(-1)).pack(side="left", padx=(0, 5))
        ttk.Button(fr_step, text="Show current", style="Primary.TButton", command=lambda: self.do_fringe_step(0)).pack(side="left", padx=(0, 5))
        ttk.Button(fr_step, text="Next pattern", command=lambda: self.do_fringe_step(1)).pack(side="left", padx=(0, 10))
        self.fr_step_status = ttk.Label(fr_step, text="Burn fringes first, then inspect each slot.", style="Muted.TLabel")
        self.fr_step_status.pack(side="left")

        self.update_fringe_info()

        # --- Playback Speed & Sequence Controls ---
        s = ttk.LabelFrame(root, text="Sequence & Pattern Display Speed", style="Card.TLabelframe", padding=10)
        s.grid(row=3, column=0, columnspan=2, sticky="ew", pady=4)
        s.columnconfigure(4, weight=1)

        ttk.Label(s, text="Display speed:").grid(row=0, column=0, sticky="w")
        self.speed_box = ttk.Combobox(
            s,
            state="readonly",
            width=26,
            values=[opt[0] for opt in SPEED_OPTIONS],
        )
        self.speed_box.grid(row=0, column=1, sticky="w", padx=(6, 6))
        self.speed_box.current(DEFAULT_SPEED_IDX)
        self.speed_box.bind("<<ComboboxSelected>>", self.show_rate)

        ttk.Button(s, text="− Slower", width=9, command=self.decrease_speed).grid(row=0, column=2, padx=(0, 4))
        ttk.Button(s, text="+ Faster", width=9, command=self.increase_speed).grid(row=0, column=3, padx=(0, 10))

        self.rate = ttk.Label(s, text="", style="Muted.TLabel")
        self.rate.grid(row=0, column=4, sticky="w")

        actions = ttk.Frame(s)
        actions.grid(row=1, column=0, columnspan=5, sticky="ew", pady=(10, 0))
        ttk.Button(actions, text="Burn 1D + Start", style="Primary.TButton", command=lambda: self.do_seq(burn=True, play=True)).pack(side="left", padx=(0, 6))
        ttk.Button(actions, text="Burn 1D", command=lambda: self.do_seq(burn=True, play=False)).pack(side="left", padx=(0, 6))
        ttk.Button(actions, text="Play", command=lambda: self.do_seq(burn=False, play=True)).pack(side="left", padx=(0, 6))
        ttk.Button(actions, text="Stop", style="Danger.TButton", command=self.do_stop).pack(side="left", padx=(0, 12))
        self.loop = tk.BooleanVar(value=False)
        ttk.Checkbutton(actions, text="Loop continuously", variable=self.loop).pack(side="left")

        self.progress = ttk.Progressbar(s, mode="determinate", maximum=100, style="Modern.Horizontal.TProgressbar")
        self.progress.grid(row=2, column=0, columnspan=5, sticky="ew", pady=(10, 0))

        # --- Console Log ---
        g = ttk.LabelFrame(root, text="Activity Log", style="Card.TLabelframe", padding=8)
        g.grid(row=4, column=0, columnspan=2, sticky="nsew", pady=(4, 0))
        root.rowconfigure(4, weight=1)
        g.rowconfigure(0, weight=1)
        g.columnconfigure(0, weight=1)

        self.log_box = tk.Text(
            g,
            height=9,
            state="disabled",
            wrap="word",
            bg=self.colors["log_bg"],
            fg=self.colors["log_fg"],
            insertbackground=self.colors["log_fg"],
            font=("Consolas", 9),
            relief="flat",
            padx=8,
            pady=6,
        )
        sb = ttk.Scrollbar(g, orient="vertical", command=self.log_box.yview)
        self.log_box.configure(yscrollcommand=sb.set)
        self.log_box.grid(row=0, column=0, sticky="nsew")
        sb.grid(row=0, column=1, sticky="ns")

        bt = ttk.Frame(g)
        bt.grid(row=1, column=0, columnspan=2, sticky="w", pady=(6, 0))
        ttk.Button(bt, text="Copy log", command=self.copy_log).pack(side="left", padx=(0, 6))
        ttk.Button(bt, text="Clear log", command=self.clear_log).pack(side="left")

    # ---------- 2D Designer & Live Preview ----------
    def read_2d_params(self):
        mode = self.mode2d.get()
        try:
            cols = max(1, min(64, int(self.cols2d.get())))
        except ValueError:
            cols = 10
        try:
            rows = max(1, min(48, int(self.rows2d.get())))
        except ValueError:
            rows = 6
        try:
            vw = max(1, min(1280, int(self.vw2d.get())))
        except ValueError:
            vw = 24
        try:
            hw = max(1, min(720, int(self.hw2d.get())))
        except ValueError:
            hw = 16
        return mode, cols, rows, vw, hw

    def update_2d_preview(self, event=None):
        mode, cols, rows, vw, hw = self.read_2d_params()
        is_checker = mode == "2D Checkerboard Mesh"
        is_sine = mode == "2D Sine Fringe Mesh"
        state_w = "disabled" if (is_checker or is_sine) else "normal"
        self.vw2d.configure(state=state_w)
        self.hw2d.configure(state=state_w)

        v_prof, h_prof = build_2d_profiles(mode, cols, rows, vw, hw)
        # Downsample 1280x720 by 5x -> 256x144 PPM image for instant preview
        v_sub = [v_prof[x * 5] for x in range(256)]
        h_sub = [h_prof[y * 5] for y in range(144)]

        buf = bytearray(256 * 144 * 3)
        idx = 0
        for hv in h_sub:
            for vv in v_sub:
                val = (vv + hv) >> 1
                buf[idx] = val
                buf[idx + 1] = val
                buf[idx + 2] = val
                idx += 3

        ppm = b"P6\n256 144\n255\n" + bytes(buf)
        self.preview_img = tk.PhotoImage(data=ppm, format="PPM")
        self.preview_canvas.delete("all")
        self.preview_canvas.create_image(0, 0, anchor="nw", image=self.preview_img)

    def do_burn_only_2d(self):
        self._start_2d_job(play_after=False)

    def do_burn_project_2d(self):
        self._start_2d_job(play_after=True)

    def _start_2d_job(self, play_after):
        try:
            cfg = self.cfg()
        except Exception as e:
            self.log(f"not started: {e}")
            return

        mode, cols, rows, vw, hw = self.read_2d_params()
        v_prof, h_prof = build_2d_profiles(mode, cols, rows, vw, hw)
        desc = f"{mode} {cols}x{rows}"
        steps = burn_steps_2d(cfg["hold"], v_prof, h_prof, desc=desc)

        self.interleave_vh.set(True)
        self.update_card_dropdown((vw,) * 11, (hw,) * 10, interleave=True)

        play_spec = None
        if play_after:
            self.speed_box.current(0)  # 1 frame (8.3 ms / card) for 120 Hz 2D fusion
            self.loop.set(True)
            self.show_rate()
            play_spec = {"hw_frames": 1, "sec_per_card": 1 / 120, "slots": tuple(range(COUNT))}

        self.log(f"burning 2D pattern [{desc}] across 21 interleaved slots...")
        self.start_job(
            steps,
            play_spec,
            loop=play_after,
            cfg=cfg,
            status_label="BURN 2D...",
        )

    # ---------- speed & helpers ----------
    def set_status(self, text, active=False):
        self.status_badge.configure(
            text=text,
            background="#FEF3C7" if active else "#EFF6FF",
            foreground="#B45309" if active else "#1D4ED8",
        )

    def current_speed(self):
        idx = max(0, self.speed_box.current())
        return SPEED_OPTIONS[idx]

    def decrease_speed(self):
        idx = self.speed_box.current()
        if idx < len(SPEED_OPTIONS) - 1:
            self.speed_box.current(idx + 1)
            self.show_rate()

    def increase_speed(self):
        idx = self.speed_box.current()
        if idx > 0:
            self.speed_box.current(idx - 1)
            self.show_rate()

    def show_rate(self, event=None):
        _, hw_frames, sec_per_card = self.current_speed()
        cps = 1.0 / sec_per_card
        total = COUNT * sec_per_card
        mode = "HW 120Hz" if hw_frames is not None else "Stepped slow"
        self.rate.configure(text=f"{cps:.3g} cards/s  •  {total:.3g} s / cycle  ({mode})")

    def log(self, text):
        line = time.strftime("%H:%M:%S ") + text
        try:
            self.log_box.configure(state="normal")
            self.log_box.insert(tk.END, line + "\n")
            self.log_box.configure(state="disabled")
            self.log_box.see(tk.END)
        except tk.TclError:
            pass
        try:
            with open(LOG_FILE, "a", encoding="utf-8") as fh:
                fh.write(line + "\n")
        except Exception:
            pass

    def clear_log(self):
        self.log_box.configure(state="normal")
        self.log_box.delete("1.0", tk.END)
        self.log_box.configure(state="disabled")

    def copy_log(self):
        self.clipboard_clear()
        self.clipboard_append(self.log_box.get("1.0", tk.END))

    def reset_patterns(self):
        self.bars_entry.delete(0, tk.END)
        self.bars_entry.insert(0, ", ".join(str(x) for x in DEFAULT_BARS))
        self.v_entry.delete(0, tk.END)
        self.v_entry.insert(0, ", ".join(str(x) for x in DEFAULT_V_WIDTHS))
        self.h_entry.delete(0, tk.END)
        self.h_entry.insert(0, ", ".join(str(x) for x in DEFAULT_H_WIDTHS))
        self.interleave_vh.set(False)
        self.update_card_dropdown(DEFAULT_V_WIDTHS, DEFAULT_H_WIDTHS, interleave=False)

    def on_interleave_toggle(self):
        try:
            self.parse_patterns()
        except ValueError:
            self.update_card_dropdown(DEFAULT_V_WIDTHS, DEFAULT_H_WIDTHS, interleave=self.interleave_vh.get())

    def update_card_dropdown(self, v_widths, h_widths, interleave=False):
        idx = max(0, self.card_box.current())
        self.cards = card_defs(v_widths, h_widths, interleave=interleave)
        self.card_box["values"] = [f"{n}  w={w}px  @0x{sl:02X}" for n, o, sl, w in self.cards]
        self.card_box.current(min(idx, len(self.cards) - 1))

    def parse_patterns(self):
        try:
            bars = tuple(float(x.strip()) for x in self.bars_entry.get().split(",") if x.strip())
        except ValueError:
            raise ValueError("Bar positions must be numbers between 0 and 1 (e.g. 0.25, 0.5, 0.75)")
        if not bars or any(not (0.0 <= b <= 1.0) for b in bars):
            raise ValueError("Provide at least one bar position between 0.0 and 1.0")

        try:
            v_widths = tuple(int(x.strip()) for x in self.v_entry.get().split(",") if x.strip())
        except ValueError:
            raise ValueError("V widths must be whole numbers")
        if len(v_widths) != 11 or any(w < 1 or w > 1280 for w in v_widths):
            raise ValueError("V1-V11 widths must have exactly 11 integers (1 to 1280)")

        try:
            h_widths = tuple(int(x.strip()) for x in self.h_entry.get().split(",") if x.strip())
        except ValueError:
            raise ValueError("H widths must be whole numbers")
        if len(h_widths) != 10 or any(w < 1 or w > 720 for w in h_widths):
            raise ValueError("H1-H10 widths must have exactly 10 integers (1 to 720)")

        interleave = self.interleave_vh.get()
        self.update_card_dropdown(v_widths, h_widths, interleave=interleave)
        return bars, v_widths, h_widths, interleave

    def refresh_ports(self, first=False):
        found = list_ports()
        self.port_info = {d: f"{desc}  {hw}" for d, desc, hw in found}
        names = {"COM6", "COM12", "COM13"} | set(self.port_info)
        values = sorted(names, key=lambda n: (len(n), n))
        self.port["values"] = values
        current = self.port.get().strip()
        ch340 = [d for d, desc, hw in found if "1A86" in hw.upper() or "CH340" in desc.upper()]
        if first or not current or (current not in self.port_info and ch340):
            self.port.set(ch340[0] if ch340 else "COM6")
        self.show_port_desc()
        self.log("ports found: " + (", ".join(f"{d} ({desc})" for d, desc, hw in found) or "none (pyserial sees no ports)"))

    def show_port_desc(self, event=None):
        p = self.port.get().strip()
        self.port_desc.configure(text=self.port_info.get(p, "not detected right now" if p else ""))

    def cfg(self):
        port = self.port.get().strip().split()[0] if self.port.get().strip() else ""
        if not port:
            raise ValueError("choose a COM port")
        try:
            baud = int(self.baud.get().strip())
        except ValueError:
            raise ValueError("Baud must be a whole number")
        try:
            hold = float(self.hold.get().strip() or "1.0")
        except ValueError:
            raise ValueError("Hold must be a number")
        if hold < 0:
            raise ValueError("Hold must be 0 or more")
        return {"port": port, "baud": baud, "hold": hold, "chunk": 64, "delay": 0.005}

    # ---------- actions ----------
    def start_job(self, steps, play_spec=None, loop=False, cfg=None, status_label="RUNNING"):
        if self.busy:
            self.log("busy - press Stop first")
            return
        try:
            cfg = cfg or self.cfg()
        except Exception as e:
            self.log(f"not started: {e}")
            return
        self.cancel.clear()
        self.busy = True
        self.progress["value"] = 0
        self.set_status(status_label, active=True)
        threading.Thread(target=self.worker, args=(cfg, steps, play_spec, loop), daemon=True).start()
        if self.poll_job is None:
            self.poll()

    def do_led(self, on):
        pkt = frame(0x08, 1 if on else 0, extra=self.led11.get())
        self.log(f"LED {'on' if on else 'off'}: sending {hexs(pkt)}")
        self.start_job([(f"LED {'on' if on else 'off'}", pkt, 0.3)], status_label="LED")

    def do_no_autooff(self):
        # Vendor command list: 54 80 04 0F ... = normal mode + NO automatic power-off.
        # Checksum is computed with the same XOR rule as every other command here.
        pkt = frame(0x04, 0x0F, extra=self.led11.get())
        self.log(f"mode normal + no auto power-off: sending {hexs(pkt)}")
        self.start_job([("no auto power-off", pkt, 0.3)], status_label="MODE")

    def on_bright_slide(self, value):
        # keep the number box in step with the slider; nothing is sent until you let go of it
        self.bright_var.set(str(int(float(value))))

    def do_brightness(self):
        # Vendor command list: 54 80 02 <value 0-249> ...
        try:
            value = int(float(self.bright_var.get().strip()))
        except ValueError:
            self.log("brightness must be a number from 0 to 249")
            return
        value = max(0, min(249, value))
        self.bright_var.set(str(value))
        self.bright_scale.set(value)
        pkt = frame(0x02, value, extra=self.led11.get())
        self.log(f"brightness {value}: sending {hexs(pkt)}")
        self.start_job([(f"brightness {value}", pkt, 0.3)], status_label="BRIGHTNESS")

    def do_seq(self, burn, play):
        try:
            cfg = self.cfg()
            label, hw_frames, sec_per_card = self.current_speed()
            steps = []
            if burn:
                bars, v_widths, h_widths, interleave = self.parse_patterns()
                steps = burn_steps_1d(cfg["hold"], bars, v_widths, h_widths, interleave=interleave)
        except Exception as e:
            self.log(f"not started: {e}")
            return

        if steps:
            self.log(f"burning {len(steps)} packets (~{len(steps) * max(cfg['hold'], 0.3):.0f} s) to slots 0x00-0x14")

        play_spec = None
        if play:
            play_spec = {"hw_frames": hw_frames, "sec_per_card": sec_per_card, "slots": tuple(range(COUNT))}
            if hw_frames is not None:
                self.log(f"play (HW): {hexs(frame(0x07, 0, hw_frames, COUNT))}  [{label}]" + ("  (loop)" if self.loop.get() else ""))
            else:
                self.log(f"play (stepped slow): {sec_per_card:.2f} s/card across 21 slots" + ("  (loop)" if self.loop.get() else ""))

        self.step_index = 0
        status = "BURNING..." if burn else "PLAYING..."
        self.start_job(steps, play_spec, bool(play and self.loop.get()), cfg, status_label=status)

    def do_stop(self):
        if self.busy:
            self.cancel.set()
            self.log("stopping after current step, then selecting slot 0...")
            return
        self.start_job([("select 0x00", frame(0x01, 0), 0.3)], status_label="STOPPING")

    def read_fringe_params(self):
        def to_int(widget, name, lo_, hi_):
            try:
                v = int(widget.get().strip())
            except ValueError:
                raise ValueError(f"{name} must be a whole number")
            if not lo_ <= v <= hi_:
                raise ValueError(f"{name} must be {lo_}-{hi_}")
            return v

        sets = []
        for key, label in (("coarse", "Coarse"), ("medium", "Medium"), ("fine", "Fine")):
            ce, se = self.fr_vars[key]
            sets.append((to_int(ce, f"{label} fringes", 1, 160), to_int(se, f"{label} steps", 3, 16)))
        lo = to_int(self.fr_lo, "low level", 0, 254)
        hi = to_int(self.fr_hi, "high level", 1, 255)
        if lo >= hi:
            raise ValueError("low level must be below high level")
        refs = self.fr_refs.get()
        total = sum(st for _, st in sets) + (2 if refs else 0)
        if total > COUNT:
            raise ValueError(f"{total} cards is more than the {COUNT} slots - reduce the steps")
        return sets, lo, hi, refs, total

    def update_fringe_info(self, event=None):
        try:
            sets, lo, hi, refs, total = self.read_fringe_params()
        except Exception as e:
            self.fr_info.configure(text=f"check inputs: {e}")
            return
        periods = " / ".join(f"{1280 / c:g}" for c, _ in sets)
        r1 = sets[1][0] / sets[0][0]
        r2 = sets[2][0] / sets[1][0]
        text = f"{total} cards ({'2 refs + ' if refs else ''}{sets[0][1]}+{sets[1][1]}+{sets[2][1]} steps) | periods {periods} px | jumps {r1:g}x, {r2:g}x | camera needs {total} triggers"
        if min(r1, r2) <= 1:
            text += "  | fringes should increase from coarse to fine"
        elif max(r1, r2) > 8:
            text += "  | jump above 8x: phase unwrapping may fail"
        self.fr_info.configure(text=text)
        if hasattr(self, "fr_speed_box"):
            self.show_fringe_rate()

    def show_fringe_rate(self, event=None):
        idx = max(0, self.fr_speed_box.current())
        label, _hw_frames, sec_per_card = SPEED_OPTIONS[idx]
        try:
            _sets, _lo, _hi, _refs, total = self.read_fringe_params()
        except Exception:
            total = 18
        self.fr_speed_info.configure(
            text=f"{sec_per_card:g} s/pattern  |  {total * sec_per_card:g} s for one {total}-pattern cycle"
        )

    def do_fringe(self, burn, play):
        try:
            cfg = self.cfg()
            speed_idx = max(0, self.fr_speed_box.current())
            label, hw_frames, sec_per_card = SPEED_OPTIONS[speed_idx]
            sets, lo, hi, refs, total = self.read_fringe_params()
            steps = []
            if burn:
                cards = fringe_set(sets[0], sets[1], sets[2], refs, lo, hi)
                self.fringe_step_labels = [label for label, _data in cards]
                self.fringe_step_index = 0
                steps = burn_steps_fringe(cfg["hold"], cards)
                if hasattr(self, "fr_step_status"):
                    self.fr_step_status.configure(
                        text=f"Ready: {len(cards)} patterns burned; use Next pattern to inspect."
                    )
        except Exception as e:
            self.log(f"not started: {e}")
            return

        if steps:
            self.log(f"burning {total} fringe cards ({len(steps)} packets, ~{len(steps) * max(cfg['hold'], 0.3):.0f} s) to slots 0x00-0x{total - 1:02X}")
        play_spec = None
        if play:
            play_spec = {"hw_frames": hw_frames, "sec_per_card": sec_per_card, "slots": tuple(range(total)), "count": total}
            if hw_frames is not None:
                self.log(f"play (HW): {hexs(frame(0x07, 0, hw_frames, total))}  [{label}]" + ("  (loop)" if self.loop.get() else ""))
            else:
                self.log(f"play (stepped slow): {sec_per_card:.2f} s/card across {total} slots" + ("  (loop)" if self.loop.get() else ""))

        self.step_index = 0
        status = "BURNING..." if burn else "PLAYING..."
        self.start_job(steps, play_spec, bool(play and self.loop.get()), cfg, status_label=status)

    def do_fringe_step(self, delta=0):
        """Select one already-burned fringe slot and hold it for visual inspection."""
        if self.busy:
            self.log("busy - press Stop and wait until READY before manual stepping")
            return
        if not self.fringe_step_labels:
            self.log("no fringe sequence recorded: click Burn Fringes first (not Burn Fringes + Start)")
            return

        new_index = self.fringe_step_index + delta
        new_index = max(0, min(len(self.fringe_step_labels) - 1, new_index))
        self.fringe_step_index = new_index
        slot = new_index
        label = self.fringe_step_labels[new_index]
        pkt = frame(0x01, slot)
        self.log(
            f"manual fringe {new_index + 1}/{len(self.fringe_step_labels)}: "
            f"{label}, slot 0x{slot:02X}: {hexs(pkt)}"
        )
        self.fr_step_status.configure(
            text=f"Pattern {new_index + 1}/{len(self.fringe_step_labels)}: {label}  |  slot 0x{slot:02X}"
        )
        self.start_job(
            [(f"fringe {new_index + 1}/{len(self.fringe_step_labels)}: {label}", pkt, 0.3)],
            status_label=f"FRINGE {new_index + 1}/{len(self.fringe_step_labels)}",
        )

    def show_card(self, index):
        name, orient, slot, w = self.cards[index]
        self.card_box.current(index)
        pkt = frame(0x01, slot)
        self.log(f"show {name} (w={w}px) slot 0x{slot:02X}: {hexs(pkt)}")
        self.start_job([(f"select {name} 0x{slot:02X}", pkt, 0.3)], status_label=f"CARD {name}")

    def do_show(self):
        i = self.card_box.current()
        if i >= 0:
            self.step_index = i
            self.show_card(i)

    def do_next(self):
        i = self.card_box.current()
        i = 0 if i < 0 else (i + 1) % len(self.cards)
        self.step_index = i
        self.show_card(i)

    def show_factory_index(self, index):
        self.factory_box.current(index)
        slot = FACTORY_2D_SLOTS[index]
        pkt = frame(0x01, slot)
        self.log(f"show factory 2D slot 0x{slot:02X}: {hexs(pkt)}")
        self.start_job([(f"factory slot 0x{slot:02X}", pkt, 0.3)], status_label=f"2D 0x{slot:02X}")

    def do_show_factory(self):
        i = self.factory_box.current()
        if i >= 0:
            self.show_factory_index(i)

    def do_next_factory(self):
        i = self.factory_box.current()
        i = 0 if i < 0 else (i + 1) % len(FACTORY_2D_SLOTS)
        self.show_factory_index(i)

    def do_scan_factory(self):
        _, _, sec_per_card = self.current_speed()
        dwell = max(sec_per_card, 0.4)
        play_spec = {"hw_frames": None, "sec_per_card": dwell, "slots": FACTORY_2D_SLOTS}
        self.log(f"scanning factory 2D slots 0x15..0x1F ({dwell:.2f} s each)" + ("  (loop)" if self.loop.get() else ""))
        self.start_job([], play_spec, bool(self.loop.get()), status_label="SCAN 2D")

    # ---------- worker thread: owns the port for the whole job ----------
    def worker(self, cfg, steps, play_spec, loop):
        import serial  # pip install pyserial
        q, cancel = self.q, self.cancel

        def tx(s, pkt, wait):
            s.reset_input_buffer()
            for i in range(0, len(pkt), cfg["chunk"]):
                s.write(pkt[i:i + cfg["chunk"]])
                s.flush()
                if cfg["delay"]:
                    time.sleep(cfg["delay"])
            if wait:
                time.sleep(wait)
            n = s.in_waiting
            return s.read(n) if n else b""

        s = None
        last = None
        for _ in range(4):
            try:
                s = serial.Serial(
                    cfg["port"],
                    cfg["baud"],
                    bytesize=8,
                    parity="N",
                    stopbits=1,
                    timeout=0.2,
                    write_timeout=2.0,
                )
                break
            except serial.SerialException as e:
                last = e
                time.sleep(0.4)
        if s is None:
            q.put(("err", f"cannot open {cfg['port']}: {last}  (is another program using it? is COM port right?)"))
            return
        try:
            if steps:
                n_ok = 0
                for i, (label, pkt, wait) in enumerate(steps):
                    if cancel.is_set():
                        break
                    q.put(("sending", label, len(pkt), i + 1, len(steps)))
                    rx = tx(s, pkt, wait)
                    if rx:
                        n_ok += 1
                    q.put(("reply", label, len(pkt), rx, i + 1, len(steps)))
                else:
                    q.put(("steps_done", n_ok, len(steps)))

            if play_spec and not cancel.is_set():
                q.put(("status", "PLAYING..."))
                hw_frames = play_spec["hw_frames"]
                sec_per_card = play_spec["sec_per_card"]
                slots = play_spec.get("slots", tuple(range(COUNT)))
                count = play_spec.get("count", COUNT)

                if hw_frames is not None and slots == tuple(range(count)):
                    play = frame(0x07, 0, hw_frames, count)
                    t0 = time.time()
                    rx = tx(s, play, 0.3)
                    q.put(("play", rx))
                    if loop:
                        period = 0.975 * count * hw_frames / 120.0
                        q.put(("info", f"looping: play re-sent every {period:.2f} s, press Stop to end"))
                        nxt = t0 + period
                        while not cancel.wait(max(0.0, nxt - time.time())):
                            tx(s, play, 0)
                            nxt += period
                else:
                    total_slots = len(slots)
                    while not cancel.is_set():
                        for idx, slot in enumerate(slots):
                            if cancel.is_set():
                                break
                            rx = tx(s, frame(0x01, slot), 0)
                            q.put(("slot_step", slot, rx, idx + 1, total_slots))
                            if cancel.wait(sec_per_card):
                                break
                        if not loop:
                            break

            if cancel.is_set():
                tx(s, frame(0x01, 0), 0.3)
                q.put(("cancelled",))
            else:
                q.put(("finished",))
        except Exception as e:
            q.put(("err", str(e)))
        finally:
            try:
                s.close()
            except Exception:
                pass

    def poll(self):
        self.poll_job = None
        try:
            while True:
                try:
                    item = self.q.get_nowait()
                except queue.Empty:
                    break
                kind = item[0]
                if kind == "status":
                    self.set_status(item[1], active=True)
                elif kind == "progress":
                    self.progress["value"] = item[1]
                elif kind == "slot_step":
                    _, slot, rx, idx, total = item
                    self.progress["value"] = 100.0 * idx / total
                    if slot in FACTORY_2D_SLOTS:
                        self.factory_box.current(FACTORY_2D_SLOTS.index(slot))
                        self.log(f"factory 2D @0x{slot:02X}: " + (hexs(rx) if rx else "no reply"))
                elif kind == "sending":
                    _, label, size, i, n = item
                    self.log(f"[{i}/{n}] sending {label} ({size} B)...")
                elif kind == "reply":
                    _, label, size, rx, i, n = item
                    self.log(f"[{i}/{n}] {label} ({size} B): " + (hexs(rx) if rx else "NO REPLY"))
                    self.progress["value"] = 100.0 * i / n
                elif kind == "steps_done":
                    self.log(f"done: {item[1]}/{item[2]} acknowledged" + ("" if item[1] == item[2] else "  <-- some packets got no reply"))
                elif kind == "play":
                    self.log("play sent: " + (hexs(item[1]) if item[1] else "no reply"))
                elif kind == "info":
                    self.log(item[1])
                elif kind == "cancelled":
                    self.log("stopped, selected slot 0")
                    self.busy = False
                    self.set_status("READY", active=False)
                elif kind == "finished":
                    self.busy = False
                    self.set_status("READY", active=False)
                elif kind == "err":
                    self.log(f"ERROR: {item[1]}")
                    self.busy = False
                    self.set_status("ERROR", active=False)
        finally:
            if self.busy and not self.closing:
                self.poll_job = self.after(100, self.poll)

    def on_close(self):
        self.closing = True
        self.cancel.set()
        self.destroy()


if __name__ == "__main__":
    App().mainloop()