#!/usr/bin/env python3
"""Draw the RoboMimic wiring diagrams as SVG (no dependencies).

    python3 docs/images/make_wiring_diagrams.py

Writes, next to this script:
  robomimic-schematic.svg   full electrical schematic (every net)
  robomimic-breadboard.svg  top view of the two-breadboard build, hole by hole

Pin numbers come from firmware/esp32/include/pins.h and must match
docs/wiring-and-pinmap.md and docs/breadboard-build-guide.md. Change all
four together.
"""
from pathlib import Path

OUT = Path(__file__).resolve().parent

RED, BLACK, BLUE, AMBER = "#d62828", "#222222", "#1f6fd1", "#d99a00"
GREEN, ORANGE, PURPLE, GREY = "#2b9348", "#f08c00", "#7b4fc9", "#8a8f98"
INK = "#2a2d34"
FONT = "font-family='DejaVu Sans, Arial, Helvetica, sans-serif'"


def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


class Svg:
    def __init__(self, w, h):
        self.w, self.h, self.items = w, h, []

    def add(self, s):
        self.items.append(s)

    def text(self, x, y, s, size=12, anchor="start", weight="normal", color=INK, italic=False):
        style = " font-style='italic'" if italic else ""
        self.add(f"<text x='{x:.1f}' y='{y:.1f}' font-size='{size}' text-anchor='{anchor}' "
                 f"font-weight='{weight}' fill='{color}'{style} {FONT}>{esc(s)}</text>")

    def line(self, x1, y1, x2, y2, color=INK, w=2, dash=None):
        d = f" stroke-dasharray='{dash}'" if dash else ""
        self.add(f"<line x1='{x1:.1f}' y1='{y1:.1f}' x2='{x2:.1f}' y2='{y2:.1f}' stroke='{color}' "
                 f"stroke-width='{w}' stroke-linecap='round'{d}/>")

    def poly(self, pts, color=INK, w=2, dash=None):
        d = f" stroke-dasharray='{dash}'" if dash else ""
        p = " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
        self.add(f"<polyline points='{p}' fill='none' stroke='{color}' stroke-width='{w}' "
                 f"stroke-linejoin='round' stroke-linecap='round'{d}/>")

    def rect(self, x, y, w, h, fill="#fff", stroke=INK, sw=1.5, rx=0, dash=None):
        d = f" stroke-dasharray='{dash}'" if dash else ""
        self.add(f"<rect x='{x:.1f}' y='{y:.1f}' width='{w:.1f}' height='{h:.1f}' rx='{rx}' "
                 f"fill='{fill}' stroke='{stroke}' stroke-width='{sw}'{d}/>")

    def circle(self, x, y, r, fill="#fff", stroke=INK, sw=1.5):
        self.add(f"<circle cx='{x:.1f}' cy='{y:.1f}' r='{r:.1f}' fill='{fill}' stroke='{stroke}' "
                 f"stroke-width='{sw}'/>")

    def dot(self, x, y, color=INK, r=4):
        self.circle(x, y, r, fill=color, stroke=color, sw=0)

    def save(self, name):
        body = "\n".join(self.items)
        svg = (f"<svg xmlns='http://www.w3.org/2000/svg' width='{self.w}' height='{self.h}' "
               f"viewBox='0 0 {self.w} {self.h}'>\n"
               f"<rect width='100%' height='100%' fill='#ffffff'/>\n{body}\n</svg>\n")
        (OUT / name).write_text(svg)
        print("wrote", OUT / name)


# --------------------------------------------------------------------------
# Schematic symbols
# --------------------------------------------------------------------------

def gnd(s, x, y, color=BLACK):
    """Ground symbol whose wire end is at (x, y)."""
    s.line(x, y, x, y + 8, color)
    s.line(x - 10, y + 8, x + 10, y + 8, color)
    s.line(x - 6, y + 12, x + 6, y + 12, color)
    s.line(x - 2, y + 16, x + 2, y + 16, color)


def supply(s, x, y, label="3V3", color=RED):
    """Supply bar whose wire end is at (x, y); the bar is above."""
    s.line(x, y, x, y - 10, color)
    s.line(x - 12, y - 10, x + 12, y - 10, color, 3)
    s.text(x, y - 16, label, 12, "middle", "bold", color)


def flag(s, x, y, label, side="right", color=INK):
    """Net label. (x, y) is the wire end; the flag points away on `side`."""
    w = 8 + 7.2 * len(label)
    h = 20
    if side == "right":
        pts = [(x, y), (x + 8, y - h / 2), (x + 8 + w, y - h / 2), (x + 8 + w, y + h / 2), (x + 8, y + h / 2)]
        tx = x + 8 + w / 2
        ty = y + 4
    elif side == "left":
        pts = [(x, y), (x - 8, y - h / 2), (x - 8 - w, y - h / 2), (x - 8 - w, y + h / 2), (x - 8, y + h / 2)]
        tx = x - 8 - w / 2
        ty = y + 4
    else:  # up
        pts = [(x, y), (x - w / 2, y - 8), (x - w / 2, y - 8 - h), (x + w / 2, y - 8 - h), (x + w / 2, y - 8)]
        tx = x
        ty = y - 8 - h / 2 + 4
    p = " ".join(f"{a:.1f},{b:.1f}" for a, b in pts)
    s.add(f"<polygon points='{p}' fill='#eef3fb' stroke='{color}' stroke-width='1.5'/>")
    s.text(tx, ty, label, 11, "middle", "bold", color)


def resistor_v(s, x, y1, y2, label, color=INK, note=None):
    """Vertical resistor (IEC box) from y1 to y2."""
    mid = (y1 + y2) / 2
    s.line(x, y1, x, mid - 16, color)
    s.rect(x - 7, mid - 16, 14, 32, "#fff", color, 2)
    s.line(x, mid + 16, x, y2, color)
    s.text(x + 12, mid + 4, label, 11, "start", "bold")
    if note:
        s.text(x + 12, mid + 18, note, 10, "start", color=GREY)


def fsr_v(s, x, y1, y2):
    mid = (y1 + y2) / 2
    resistor_v(s, x, y1, y2, "FSR 402", note="on gripper jaw")
    s.line(x - 14, mid + 14, x + 14, mid - 14, INK, 1.5)
    s.line(x + 14, mid - 14, x + 8, mid - 13, INK, 1.5)
    s.line(x + 14, mid - 14, x + 13, mid - 8, INK, 1.5)


def cap_v(s, x, y1, y2, label=None, polar=False, color=INK, label_left=False):
    """Vertical capacitor from y1 (top) to y2 (bottom)."""
    mid = (y1 + y2) / 2
    s.line(x, y1, x, mid - 3, color)
    s.line(x - 10, mid - 3, x + 10, mid - 3, color, 2.5)
    if polar:
        s.add(f"<path d='M {x-10} {mid+6} Q {x} {mid+1} {x+10} {mid+6}' fill='none' "
              f"stroke='{color}' stroke-width='2.5'/>")
        s.text(x - 16, mid - 6, "+", 12, "middle", "bold")
        s.line(x, mid + 3, x, y2, color)
    else:
        s.line(x - 10, mid + 3, x + 10, mid + 3, color, 2.5)
        s.line(x, mid + 3, x, y2, color)
    if label:
        if label_left:
            s.text(x - 14, mid + 4, label, 10, "end")
        else:
            s.text(x + 14, mid + 4, label, 10)


def switch_v(s, x, y1, y2, nc=False):
    """Vertical push switch from y1 to y2. NO: open; NC: bar touching."""
    mid = (y1 + y2) / 2
    s.line(x, y1, x, mid - 10, INK)
    s.line(x, mid + 10, x, y2, INK)
    s.dot(x, mid - 10, INK, 2.5)
    s.dot(x, mid + 10, INK, 2.5)
    if nc:
        s.line(x - 2, mid - 10, x + 12, mid + 12, INK, 2)
        s.text(x - 6, mid + 4, "NC", 10, "end", "bold")
    else:
        s.line(x, mid + 10, x + 12, mid - 10, INK, 2)
        s.text(x - 6, mid + 4, "NO", 10, "end", "bold")


def panel(s, x, y, w, h, title):
    s.rect(x, y, w, h, "#f8f9fb", "#c8ccd4", 1.2, 10)
    s.text(x + 14, y + 24, title, 14, "start", "bold")


# --------------------------------------------------------------------------
# Schematic
# --------------------------------------------------------------------------

def schematic():
    s = Svg(1700, 1300)
    s.text(30, 40, "RoboMimic — full electrical schematic", 22, "start", "bold")
    s.text(30, 64, "ESP32 DevKit (38-pin) · Raspberry Pi 5 · PCA9685 + 6× MG996R · "
           "matching labels (GPIO21, 3V3 …) are the same wire", 13, color=GREY)

    # ---------------- ESP32 ----------------
    bx, by, bw, bh = 610, 120, 220, 640
    s.rect(bx, by, bw, bh, "#eaf4ec", INK, 2, 8)
    s.text(bx + bw / 2, by + 26, "ESP32 DevKit V1", 15, "middle", "bold")
    s.text(bx + bw / 2, by + 44, "ESP32-WROOM-32, 38-pin", 11, "middle", color=GREY)
    s.text(bx + bw / 2, by + bh - 40, "Wi-Fi off", 11, "middle", color=GREY)
    s.text(bx + bw / 2, by + bh - 24, "Never connect 6 V here", 11, "middle", "bold", RED)

    left = [("3V3", "3V3 out", RED), ("GND", "GND", BLACK), ("GPIO34", "IO34 ADC1", ORANGE),
            ("GPIO32", "IO32", PURPLE), ("GPIO25", "IO25", PURPLE), ("GPIO26", "IO26", PURPLE),
            ("GPIO27", "IO27", PURPLE), ("GPIO36", "VP IO36", GREY), ("GPIO39", "VN IO39", GREY),
            ("GPIO35", "IO35", GREY), ("GPIO33", "IO33", GREY), ("GPIO4", "IO4 ADC2", GREY),
            ("GPIO13", "IO13 ADC2", GREY)]
    for i, (net, pin, col) in enumerate(left):
        y = 180 + i * 42
        s.text(bx + 8, y + 4, pin, 11)
        s.line(bx, y, bx - 30, y, col if col != GREY else INK, 2)
        if net == "3V3":
            s.line(bx - 30, y, bx - 30, y - 14, RED)
            s.line(bx - 42, y - 14, bx - 18, y - 14, RED, 3)
            s.text(bx - 50, y - 10, "3V3", 12, "end", "bold", RED)
        elif net == "GND":
            gnd(s, bx - 30, y)
        else:
            flag(s, bx - 30, y, net, "left", INK)

    # SDA/SCL run straight into panel D as the bus lines
    s.text(bx + bw - 8, 194, "IO21 SDA", 11, "end")
    s.text(bx + bw - 8, 236, "IO22 SCL", 11, "end")
    right = [(316, "IO17 TX2", "GPIO17 · TX2", GREEN), (358, "IO16 RX2", "GPIO16 · RX2", GREEN)]
    for y, pin, net, col in right:
        s.text(bx + bw - 8, y + 4, pin, 11, "end")
        s.line(bx + bw, y, bx + bw + 25, y, col)
        flag(s, bx + bw + 25, y, net, "right", col)
    y = 442
    s.text(bx + bw - 8, y + 4, "GND", 11, "end")
    s.line(bx + bw, y, bx + bw + 30, y, BLACK)
    gnd(s, bx + bw + 30, y)
    y = 526
    s.text(bx + bw - 8, y + 4, "5V / VIN", 11, "end")
    s.line(bx + bw, y, bx + bw + 20, y, GREY, 2, "4 3")
    s.text(bx + bw + 26, y + 4, "not connected", 11, color=GREY, italic=True)

    # USB at the bottom edge
    ux = bx + bw / 2
    s.rect(ux - 22, by + bh - 6, 44, 14, "#d9dde3", INK, 1.5, 2)
    s.line(ux, by + bh + 8, ux, by + bh + 46, INK, 3)
    flag(s, ux, by + bh + 46, "USB ↔ Pi 5 USB 2 (5 V + data)", "right")

    # ---------------- Panel A: FSR ----------------
    panel(s, 30, 100, 470, 250, "A · Grip force sensor (FSR 402 divider)")
    x = 150
    supply(s, x, 165)
    s.line(x, 165, x, 180, RED)
    fsr_v(s, x, 180, 245)
    s.line(x, 245, x, 262)
    s.dot(x, 262)
    resistor_v(s, x, 262, 322, "10 kΩ")
    gnd(s, x, 322)
    s.line(x, 262, 330, 262, ORANGE)
    flag(s, 330, 262, "GPIO34", "right")
    s.text(270, 300, "no press ≈ 0 V", 11, color=GREY)
    s.text(270, 316, "hard press → up to ~3 V", 11, color=GREY)

    # ---------------- Panel B: safety inputs ----------------
    panel(s, 30, 365, 470, 250, "B · Safety inputs (switch to GND, INPUT_PULLUP)")
    cols = [(90, "GPIO32", True, ["E-stop", "contact 2"]), (200, "GPIO25", False, ["Limit", "base"]),
            (310, "GPIO26", False, ["Limit", "shoulder"]), (420, "GPIO27", False, ["Limit", "elbow"])]
    for x, net, nc, cap in cols:
        flag(s, x, 432, net, "up")
        s.line(x, 432, x, 455, PURPLE)
        s.dot(x, 455)
        switch_v(s, x, 455, 525, nc)
        gnd(s, x, 525)
        s.line(x, 455, x + 38, 455)
        cap_v(s, x + 38, 455, 515, None)
        gnd(s, x + 38, 515)
        s.text(x + 50, 492, "100n", 9, color=GREY)
        s.text(x, 562, cap[0], 11, "middle", "bold")
        s.text(x, 576, cap[1], 11, "middle", "bold")
    s.text(44, 594, "E-stop: pressed = contact opens = pin HIGH.  Limit switch: hit = pin LOW.", 10,
           color=GREY)
    s.text(44, 607, "The firmware does not read these four pins yet (status bits 0-3 reserved).", 10,
           color=GREY)

    # ---------------- Panel C: feedback ----------------
    panel(s, 30, 630, 470, 300, "C · Servo position feedback (optional)")
    fb = [("CH0 base", "GPIO36"), ("CH1 shoulder", "GPIO39"), ("CH2 elbow", "GPIO35"),
          ("CH3 wrist pitch", "GPIO33"), ("CH4 wrist roll", "GPIO4"), ("CH5 gripper", "GPIO13")]
    for i, (joint, net) in enumerate(fb):
        y = 680 + i * 38
        s.rect(46, y - 11, 170, 22, "#fff", GREY, 1.2, 4)
        s.text(56, y + 4, f"{joint} pot wiper", 11)
        s.line(216, y, 360, y)
        s.dot(300, y)
        cap_v(s, 300, y, y + 18, None)
        s.line(286, y + 18, 314, y + 18, BLACK, 1.5)
        flag(s, 360, y, net, "right")
    s.text(44, 906, "100 nF from each pin to GND. Measure the wiper first: it must stay < 3.3 V.", 10,
           color=GREY)
    s.text(44, 920, "If higher, add 10 kΩ in series (at the servo) + 20 kΩ from the pin to GND.", 10,
           color=GREY)

    # ---------------- Panel D: I2C ----------------
    panel(s, 970, 100, 700, 400, "D · I²C bus — 400 kHz, 3.3 V, no extra pull-ups needed")
    sda_y, scl_y = 190, 232
    s.line(830, sda_y, 1650, sda_y, BLUE, 3)
    s.line(830, scl_y, 1650, scl_y, AMBER, 3)
    s.text(1650, sda_y - 7, "SDA bus (GPIO21)", 11, "end", "bold", BLUE)
    s.text(1650, scl_y - 7, "SCL bus (GPIO22)", 11, "end", "bold", AMBER)
    mods = [
        (990, "PCA9685", "0x40", "servo driver · base",
         ["OE → not connected", "V+ pin on logic header", "→ not connected"]),
        (1160, "SSD1306 OLED", "0x3C", "0.96\" display · base",
         ["pin order varies:", "check VCC/GND labels"]),
        (1330, "MPU6050 GY-521", "0x68", "IMU · on gripper",
         ["AD0 → GND", "INT, XDA, XCL → n.c."]),
        (1500, "VL53L0X", "0x29", "distance · on gripper",
         ["XSHUT, GPIO1 → n.c."]),
    ]
    for x, name, addr, where, notes in mods:
        w, top, h = 155, 262, 150
        s.rect(x, top, w, h, "#ffffff", INK, 1.8, 6)
        s.text(x + w / 2, top + 42, name, 13, "middle", "bold")
        s.text(x + w / 2, top + 58, f"I²C {addr}", 12, "middle", "bold", BLUE)
        s.text(x + w / 2, top + 74, where, 10, "middle", color=GREY)
        for k, n in enumerate(notes):
            s.text(x + w / 2, top + 94 + k * 13, n, 9.5, "middle", color=GREY)
        # top pins SDA, SCL
        px_sda, px_scl = x + 40, x + 110
        s.text(px_sda, top + 16, "SDA", 10, "middle")
        s.text(px_scl, top + 16, "SCL", 10, "middle")
        s.line(px_sda, top, px_sda, sda_y, BLUE)
        s.dot(px_sda, sda_y, BLUE)
        s.line(px_scl, top, px_scl, scl_y, AMBER)
        s.dot(px_scl, scl_y, AMBER)
        # bottom pins VCC, GND
        px_v, px_g = x + 40, x + 110
        s.text(px_v, top + h - 6, "VCC", 10, "middle")
        s.text(px_g, top + h - 6, "GND", 10, "middle")
        s.line(px_v, top + h, px_v, top + h + 30, RED)
        s.line(px_v - 10, top + h + 30, px_v + 10, top + h + 30, RED, 3)
        s.text(px_v, top + h + 46, "3V3", 11, "middle", "bold", RED)
        s.line(px_g, top + h, px_g, top + h + 22)
        gnd(s, px_g, top + h + 22)

    # ---------------- Panel E: Raspberry Pi 5 ----------------
    panel(s, 970, 515, 700, 415, "E · Raspberry Pi 5 (own 27 W USB-C supply)")
    px, py, pw, ph = 1330, 540, 300, 275
    s.rect(px, py, pw, ph, "#fdf0f0", INK, 2, 8)
    s.text(px + pw / 2, py + 26, "Raspberry Pi 5", 15, "middle", "bold")
    s.text(px + pw / 2, py + 44, "UART0 = /dev/ttyAMA0 (dtparam=uart0=on)", 10, "middle", color=GREY)
    pins = [(610, "pin 8 · GPIO14 TXD", GREEN), (650, "pin 10 · GPIO15 RXD", GREEN),
            (690, "pin 6 · GND", BLACK), (740, "USB 2 port (black)", INK),
            (780, "USB 3 port (blue)", INK)]
    for y, label, col in pins:
        s.text(px + 8, y + 4, label, 11)
    # UART crossover: ESP RX2 <- Pi TXD, ESP TX2 -> Pi RXD
    flag(s, 1160, 610, "GPIO16 · RX2", "left", GREEN)
    s.line(1160, 610, px, 610, GREEN)
    s.text(1245, 603, "◀ Pi TX → ESP RX", 10, "middle", color=GREY)
    flag(s, 1160, 650, "GPIO17 · TX2", "left", GREEN)
    s.line(1160, 650, px, 650, GREEN)
    s.text(1245, 643, "ESP TX → Pi RX ▶", 10, "middle", color=GREY)
    s.line(px, 690, 1240, 690, BLACK)
    gnd(s, 1240, 690)
    flag(s, 1160, 740, "USB ↔ ESP32 USB", "left")
    s.line(1160, 740, px, 740)
    s.rect(1100, 770, 110, 26, "#fff", INK, 1.5, 4)
    s.text(1155, 787, "USB webcam", 11, "middle", "bold")
    s.line(1210, 780, px, 780)
    # USB-C power
    s.line(px + pw / 2, py + ph, px + pw / 2, py + ph + 40)
    s.rect(px + pw / 2 - 110, py + ph + 40, 220, 30, "#fff", INK, 1.5, 4)
    s.text(px + pw / 2, py + ph + 60, "Official 27 W USB-C (5 V 5 A)", 11, "middle", "bold")
    s.text(990, 905, "115200 baud 8N1, 3.3 V logic on both sides — cross TX/RX, share GND.", 11,
           color=GREY)

    # ---------------- Panel F: servo power ----------------
    panel(s, 30, 950, 1640, 330,
          "F · Servo power — heavy wires, never through the breadboard (16 AWG or thicker)")
    top, bot = 1040, 1170
    # PSU
    s.rect(60, 1010, 150, 190, "#fff6e0", INK, 2, 6)
    s.text(135, 1050, "6 V PSU", 14, "middle", "bold")
    s.text(135, 1068, "15–20 A", 12, "middle")
    s.text(135, 1084, "trim to 6.0 V", 10, "middle", color=GREY)
    s.text(196, top + 4, "+", 14, "middle", "bold", RED)
    s.text(196, bot + 4, "−", 14, "middle", "bold", BLACK)
    # + line: fuse, E-stop contact 1
    s.line(210, top, 300, top, RED, 4)
    s.rect(300, top - 12, 80, 24, "#fff", INK, 2, 3)
    s.line(300, top, 380, top, INK, 1)
    s.text(340, top - 18, "Fuse 15 A", 11, "middle", "bold")
    s.line(380, top, 460, top, RED, 4)
    # NC contact horizontal
    s.dot(460, top, INK, 3)
    s.dot(520, top, INK, 3)
    s.line(458, top + 2, 522, top - 4, INK, 2.5)
    s.line(490, top - 2, 490, top - 22, INK, 1.5, "3 3")
    s.rect(474, top - 34, 32, 12, "#e63946", INK, 1, 6)
    s.text(490, top + 26, "E-stop contact 1 (NC, ≥10 A)", 11, "middle", "bold")
    s.text(490, top + 40, "same button as contact 2 (panel B)", 10, "middle", color=GREY)
    s.line(520, top, 760, top, RED, 4)
    s.line(210, bot, 760, bot, BLACK, 4)
    # bulk capacitor
    s.dot(660, top, RED)
    s.dot(660, bot, BLACK)
    cap_v(s, 660, top, bot, None, polar=True)
    s.text(676, 1100, "1000 µF", 11, "start", "bold")
    s.text(676, 1114, "≥ 10 V", 10, color=GREY)
    s.text(676, 1128, "mind polarity", 10, color=GREY)
    # PCA9685 power terminal
    s.rect(760, 1000, 230, 210, "#ffffff", INK, 2, 6)
    s.text(875, 1030, "PCA9685 board", 14, "middle", "bold")
    s.text(770, top + 4, "V+ screw terminal", 11)
    s.text(770, bot + 4, "GND screw terminal", 11)
    s.text(875, 1090, "GND here = logic GND", 10, "middle", color=GREY)
    s.text(875, 1104, "(joined on the board):", 10, "middle", color=GREY)
    s.text(875, 1118, "the common ground point", 10, "middle", "bold")
    s.text(875, 1196, "logic side: panel D", 10, "middle", color=GREY)
    # servos
    joints = ["Base", "Shoulder", "Elbow", "Wrist pitch", "Wrist roll", "Gripper"]
    s.line(990, 1060, 1080 + 5 * 98, 1060, INK, 3)
    s.text(1000, 1050, "servo headers CH0–CH5 (3 wires each: GND / V+ / PWM)", 11, "start", "bold")
    for i, j in enumerate(joints):
        x = 1080 + i * 98
        s.line(x, 1060, x, 1120, INK, 3)
        s.dot(x, 1060, INK, 4.5)
        s.circle(x, 1150, 30, "#fff", INK, 2)
        s.text(x, 1155, "M", 16, "middle", "bold")
        s.text(x, 1200, f"CH{i} {j}", 11, "middle", "bold")
        s.text(x, 1214, "MG996R", 10, "middle", color=GREY)
    s.text(1080 - 30, 1246, "Each 3-pin servo plug: brown/black = GND, red = V+, orange/yellow = PWM "
           "(50 Hz). Stall ≈ 2.5 A per servo.", 11, color=GREY)
    s.text(60, 1246, "Set the PSU to 6.0 V with a meter BEFORE plugging servos.", 11, "start", "bold",
           RED)
    s.text(60, 1262, "Never feed the Pi or the ESP32 from this supply.", 11, "start", "bold", RED)
    s.save("robomimic-schematic.svg")


# --------------------------------------------------------------------------
# Breadboard layout
# --------------------------------------------------------------------------

P = 18           # px per 0.1" hole pitch
OX, OY = 70, 150  # pixel origin of hole x=0, row 0


def hx(x):
    return OX + x * P


def hy(r):
    return OY + r * P


# Hole x positions (in pitches). Left board keeps only its left rail, right
# board keeps only its right rail, and the boards sit so that left-board
# column j and right-board column a are exactly 1.0" apart (ESP32 row pitch).
COL = {
    "L+": 0, "L-": 1,
    "La": 3, "Lb": 4, "Lc": 5, "Ld": 6, "Le": 7, "Lf": 10, "Lg": 11, "Lh": 12, "Li": 13, "Lj": 14,
    "Ra": 24, "Rb": 25, "Rc": 26, "Rd": 27, "Re": 28, "Rf": 31, "Rg": 32, "Rh": 33, "Ri": 34, "Rj": 35,
    "R-": 37, "R+": 38,
}

# ESP32-DevKitC 38-pin, antenna toward row 45, USB toward row 63.
ESP_LEFT = ["3V3", "EN", "VP 36", "VN 39", "34", "35", "32", "33", "25", "26", "27", "14", "12",
            "GND", "13", "SD2", "SD3", "CMD", "5V"]
ESP_RIGHT = ["GND", "23", "22", "TX0", "RX0", "21", "GND", "19", "18", "5", "17", "16", "4", "0",
             "2", "15", "SD1", "SD0", "CLK"]
ESP_ROW0 = 45
USED = {"3V3", "VP 36", "VN 39", "34", "35", "32", "33", "25", "26", "27", "GND", "13", "22", "21",
        "17", "16", "4"}


def H(name):
    """'Lc22' -> pixel coords of that hole."""
    col = name[:2] if name[1] in "+-" else name[:2]
    row = int(name[2:])
    return hx(COL[col]), hy(row)


def breadboard():
    s = Svg(1580, 1460)
    s.text(30, 36, "RoboMimic — breadboard layout (top view)", 22, "start", "bold")
    s.text(30, 58, "Two 830-point breadboards. Left board: right power rail removed. Right board: "
           "left power rail removed. ESP32 bridges the gap.", 12, color=GREY)
    s.text(30, 75, "Hole names: L/R = board, letter = column, number = row (e.g. Rb50 = right board, "
           "column b, row 50). Numbers in circles = off-board wires, see the list.", 12, color=GREY)

    # boards
    for x0, x1, name in [(-0.9, 15.0, "LEFT board"), (23.0, 38.9, "RIGHT board")]:
        s.rect(hx(x0), hy(0.2), (x1 - x0) * P, 63.6 * P, "#f4f1ea", "#b9b2a3", 1.5, 8)
        s.text((hx(x0) + hx(x1)) / 2, hy(67.0), name, 13, "middle", "bold", GREY)
    # centre gaps
    for gx in (8.5, 29.5):
        s.rect(hx(gx) - 0.6 * P, hy(0.4), 1.2 * P, 63.2 * P, "#e2ddd1", "none", 0)
    # rail stripes
    for xc, col in [(0, RED), (1, BLUE), (37, BLUE), (38, RED)]:
        s.line(hx(xc) + (-0.55 if xc in (0, 37) else 0.55) * P, hy(0.6),
               hx(xc) + (-0.55 if xc in (0, 37) else 0.55) * P, hy(63.4), col, 2)
    s.text(hx(0), hy(64.6), "+3V3", 11, "middle", "bold", RED)
    s.text(hx(1), hy(65.6), "GND", 11, "middle", "bold", BLACK)
    s.text(hx(37), hy(65.6), "GND", 11, "middle", "bold", BLACK)
    s.text(hx(38), hy(64.6), "+3V3", 11, "middle", "bold", RED)

    # holes
    for name, x in COL.items():
        for r in range(1, 64):
            s.add(f"<rect x='{hx(x)-3.5:.1f}' y='{hy(r)-3.5:.1f}' width='7' height='7' rx='1.5' "
                  f"fill='#5b574f' opacity='0.55'/>")
    # labels
    for name, x in COL.items():
        if name[1] in "+-":
            continue
        s.text(hx(x), hy(64.7), name[1], 10, "middle", "bold", GREY)
    for r in (1, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 63):
        s.text(hx(-1.7), hy(r) + 4, str(r), 9, "middle", color=GREY)
        s.text(hx(15.9) - 2, hy(r) + 4, str(r), 9, "middle", color=GREY)
        s.text(hx(22.2) + 2, hy(r) + 4, str(r), 9, "middle", color=GREY)
        s.text(hx(39.7), hy(r) + 4, str(r), 9, "middle", color=GREY)

    # ESP32 module
    ex0, ex1 = hx(13.45), hx(24.55)
    s.rect(ex0, hy(42.3), ex1 - ex0, hy(64.9) - hy(42.3), "#1b4f72", "#0e2f45", 2, 4)
    s.rect(hx(15.2), hy(42.5), hx(22.8) - hx(15.2), 2.0 * P, "#c9a227", "#8a6d12", 1, 2)
    s.text((ex0 + ex1) / 2, hy(43.7), "antenna", 10, "middle", "bold", "#3d2f00")
    s.rect(hx(16.9), hy(45.0), hx(21.1) - hx(16.9), 7.5 * P, "#b8bec7", "#7b828c", 1, 2)
    s.text((ex0 + ex1) / 2, hy(48.3), "ESP32-", 9, "middle", "bold", "#22303d")
    s.text((ex0 + ex1) / 2, hy(49.1), "WROOM-32", 9, "middle", "bold", "#22303d")
    s.text((ex0 + ex1) / 2, hy(54.5), "ESP32 DevKit", 12, "middle", "bold", "#ffffff")
    s.text((ex0 + ex1) / 2, hy(55.6), "38-pin, chip up", 10, "middle", color="#d6e4f0")
    s.rect(hx(17.3), hy(63.6), hx(20.7) - hx(17.3), 1.6 * P, "#c0c4ca", "#555", 1, 2)
    s.text((ex0 + ex1) / 2, hy(64.6) + 2, "USB", 9, "middle", "bold", "#222")
    for i, lab in enumerate(ESP_LEFT):
        r = ESP_ROW0 + i
        used = lab in USED
        s.circle(hx(14), hy(r), 5, "#f2c14e" if used else "#c8c8c8", "#6b5310", 1)
        s.text(hx(14) + 9, hy(r) + 4, lab, 9.5, "start", "bold" if used else "normal",
               "#ffffff" if used else "#9fb3c4")
    for i, lab in enumerate(ESP_RIGHT):
        r = ESP_ROW0 + i
        used = lab in USED
        s.circle(hx(24), hy(r), 5, "#f2c14e" if used else "#c8c8c8", "#6b5310", 1)
        s.text(hx(24) - 9, hy(r) + 4, lab, 9.5, "end", "bold" if used else "normal",
               "#ffffff" if used else "#9fb3c4")
    # USB cable
    s.poly([((ex0 + ex1) / 2, hy(66.2)), ((ex0 + ex1) / 2, hy(68.5))], "#444", 7)
    s.text((ex0 + ex1) / 2, hy(69.6), "USB cable → Raspberry Pi 5, black USB 2 port", 11, "middle",
           "bold")

    # ---- wires ----
    def wire(a, b, color, bend=0.0, w=4.5):
        x1, y1 = H(a) if isinstance(a, str) else a
        x2, y2 = H(b) if isinstance(b, str) else b
        mx, my = (x1 + x2) / 2, (y1 + y2) / 2
        dx, dy = x2 - x1, y2 - y1
        cx, cy = mx - dy * bend, my + dx * bend
        s.add(f"<path d='M {x1:.1f} {y1:.1f} Q {cx:.1f} {cy:.1f} {x2:.1f} {y2:.1f}' fill='none' "
              f"stroke='#00000055' stroke-width='{w+2}' stroke-linecap='round'/>")
        s.add(f"<path d='M {x1:.1f} {y1:.1f} Q {cx:.1f} {cy:.1f} {x2:.1f} {y2:.1f}' fill='none' "
              f"stroke='{color}' stroke-width='{w}' stroke-linecap='round'/>")
        for x, y in ((x1, y1), (x2, y2)):
            s.circle(x, y, 3.5, color, "#000", 1)

    def part(a, b, kind, label):
        x1, y1 = H(a)
        x2, y2 = H(b)
        s.line(x1, y1, x2, y2, "#9a9a9a", 2)
        mx, my = (x1 + x2) / 2, (y1 + y2) / 2
        if kind == "R":
            s.rect(mx - 9, my - 5, 18, 10, "#e9cf9c", "#7a5c1e", 1, 4)
        else:
            s.rect(mx - 6, my - 6, 12, 12, "#f0c419", "#8a6d12", 1, 6)
        for x, y in ((x1, y1), (x2, y2)):
            s.circle(x, y, 2.5, "#9a9a9a", "#555", 0.8)
        if label:
            s.text(mx, my - 9, label, 9, "middle", "bold")

    # rail bridges across the top
    s.poly([H("L+2"), (hx(0), hy(-0.9)), (hx(38), hy(-0.9)), H("R+2")], RED, 4.5)
    s.poly([H("L-3"), (hx(1), hy(-0.1)), (hx(37), hy(-0.1)), H("R-3")], BLACK, 4.5)
    for h in ("L+2", "R+2", "L-3", "R-3"):
        x, y = H(h)
        s.circle(x, y, 3.5, RED if "+" in h else BLACK, "#000", 1)
    s.text(hx(19), hy(-0.9) - 6, "rail jumpers: + to +, GND to GND", 10, "middle", "bold", GREY)

    # ESP32 power
    wire("Lf45", "L+45", RED, 0.25)
    wire("Lf58", "L-58", BLACK, 0.25)
    wire("Re45", "R-45", BLACK, -0.12)
    # I2C hub
    wire("Re30", "Rf30", BLUE, 0.3, 3.5)
    wire("Re33", "Rf33", AMBER, 0.3, 3.5)
    wire("Rb50", "Ra30", BLUE, 0.12)
    wire("Rb47", "Ra33", AMBER, -0.18)
    # FSR divider
    wire("La20", "L+20", RED, 0.3, 3.5)
    part("La22", "L-22", "R", "10k")
    wire("Le22", "Lf49", ORANGE, -0.18)
    # bridges + 100 nF for switch and feedback rows
    for r in (47, 48, 50, 51, 52, 53, 54, 55, 59):
        color = PURPLE if r in (51, 53, 54, 55) else GREY
        wire(f"Lf{r}", f"Le{r}", color, 0.15 if r % 2 else -0.15, 3)
        part(f"La{r}", f"L-{r}", "C", None)
    wire("Re57", "Rf57", GREY, 0.25, 3)
    part("Rj57", "R-57", "C", None)
    s.text(hx(2.0), hy(45.9), "100 nF", 9, "middle", "bold")

    # numbered off-board markers
    markers = [
        (1, "Rb30", "PCA9685 SDA"), (2, "Rc30", "OLED SDA"), (3, "Rd30", "MPU6050 SDA"),
        (4, "Rg30", "VL53L0X SDA"),
        (5, "Rb33", "PCA9685 SCL"), (6, "Rc33", "OLED SCL"), (7, "Rd33", "MPU6050 SCL"),
        (8, "Rg33", "VL53L0X SCL"),
        (9, "R+20", "PCA9685 VCC"), (10, "R-20", "PCA9685 GND"),
        (11, "R+22", "OLED VCC"), (12, "R-22", "OLED GND"),
        (13, "R+24", "MPU6050 VCC"), (14, "R-24", "MPU6050 GND"),
        (15, "R+26", "VL53L0X VIN"), (16, "R-26", "VL53L0X GND"),
        (17, "Rc56", "Pi pin 8 (GPIO14 TXD)"), (18, "Rc55", "Pi pin 10 (GPIO15 RXD)"),
        (19, "R-40", "Pi pin 6 (GND)"),
        (20, "Lc20", "FSR 402 lead 1"), (21, "Lc22", "FSR 402 lead 2"),
        (22, "Lc51", "E-stop contact 2, terminal 1"), (23, "L-36", "E-stop contact 2, terminal 2"),
        (24, "Lc53", "Limit base, NO"), (25, "L-38", "Limit base, COM"),
        (26, "Lc54", "Limit shoulder, NO"), (27, "L-40", "Limit shoulder, COM"),
        (28, "Lc55", "Limit elbow, NO"), (29, "L-42", "Limit elbow, COM"),
        (30, "Lc47", "CH0 base pot wiper"), (31, "Lc48", "CH1 shoulder pot wiper"),
        (32, "Lc50", "CH2 elbow pot wiper"), (33, "Lc52", "CH3 wrist pitch pot wiper"),
        (34, "Rh57", "CH4 wrist roll pot wiper"), (35, "Lc59", "CH5 gripper pot wiper"),
    ]
    group_col = {range(1, 9): "#1f6fd1", range(9, 17): RED, range(17, 20): GREEN,
                 range(20, 22): ORANGE, range(22, 30): PURPLE, range(30, 36): GREY}

    def mcol(n):
        for rg, c in group_col.items():
            if n in rg:
                return c
        return INK

    for n, h, _ in markers:
        x, y = H(h)
        c = mcol(n)
        s.circle(x, y, 8.5, "#ffffff", c, 2.2)
        s.text(x, y + 3.5, str(n), 9 if n < 10 else 8, "middle", "bold", c)

    # legend
    lx, ly = 840, 110
    s.rect(lx - 15, ly - 10, 740 - 20, 1240, "#fbfbfc", "#d0d4da", 1.2, 10)
    s.text(lx, ly + 16, "Off-board wires (female → male jumpers)", 15, "start", "bold")
    groups = [("I²C data (blue = SDA, yellow = SCL)", 1, 8),
              ("I²C module power — to the right-board rails", 9, 16),
              ("Raspberry Pi 5 GPIO header", 17, 19),
              ("FSR 402 (either lead either way)", 20, 21),
              ("E-stop contact 2 and limit switches", 22, 29),
              ("Servo pot wipers (optional, section 11)", 30, 35)]
    y = ly + 46
    for title, a, b in groups:
        s.text(lx, y, title, 12, "start", "bold", mcol(a))
        y += 18
        for n, h, what in markers[a - 1:b]:
            s.circle(lx + 10, y - 4, 8.5, "#fff", mcol(n), 2)
            s.text(lx + 10, y - 0.5, str(n), 9 if n < 10 else 8, "middle", "bold", mcol(n))
            s.text(lx + 28, y, f"{h:<5}", 11, "start", "bold")
            s.text(lx + 80, y, what, 11)
            y += 19
        y += 8

    y += 6
    s.text(lx, y, "On-board jumpers and parts", 15, "start", "bold")
    y += 22
    rows = [
        (RED, "Lf45 → L+  (ESP32 3V3 to rail)   ·   L+ ↔ R+ across the top"),
        (BLACK, "Lf58 → L−, Re45 → R−  (ESP32 GND)   ·   L− ↔ R− across the top"),
        (BLUE, "Rb50 (GPIO21) → Ra30 · bridge Re30–Rf30 = SDA bus, row 30"),
        (AMBER, "Rb47 (GPIO22) → Ra33 · bridge Re33–Rf33 = SCL bus, row 33"),
        (ORANGE, "Le22 → Lf49 (GPIO34) · La20 → L+ · 10 kΩ La22 → L−"),
        (PURPLE, "bridge f→e, rows 51, 53, 54, 55 (E-stop, limits)"),
        (GREY, "bridge f→e, rows 47, 48, 50, 52, 59 · Re57 → Rf57 (feedback)"),
        ("#f0c419", "100 nF: La → L− on rows 47 48 50 51 52 53 54 55 59; Rj57 → R−"),
    ]
    for col, txt in rows:
        s.line(lx, y - 4, lx + 22, y - 4, col, 5)
        s.text(lx + 30, y, txt, 11)
        y += 20

    y += 10
    s.text(lx, y, "Rules", 15, "start", "bold")
    y += 20
    for t in ["Nothing on this breadboard ever touches the 6 V servo supply.",
              "Servo power goes PSU → fuse → E-stop → PCA9685 screw terminal (schematic F).",
              "Leave ESP32 5V, EN, IO0, IO2, IO5, IO12, IO15 and SD/CMD/CLK unconnected.",
              "Check your rails: many 830 boards split each rail in the middle (row 30–35).",
              "Follow the printed pin labels if your ESP32 row order differs from this one."]:
        s.text(lx, y, "• " + t, 11)
        y += 18

    s.save("robomimic-breadboard.svg")


if __name__ == "__main__":
    schematic()
    breadboard()
