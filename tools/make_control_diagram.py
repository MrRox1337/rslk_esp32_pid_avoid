"""Regenerate the README control system block diagram docs/img/control_loops.svg.
It follows controlStep() in control.cpp; edit them together.
Usage: python tools/make_control_diagram.py"""
import os, sys

ROOT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
OUT = os.path.join(ROOT, "docs", "img", "control_loops.svg")

STYLE = """<style>
.bg{fill:#fcfcfb}.t{fill:#0b0b0b}.s{fill:#52514e}.m{fill:#898781}
.box{fill:#f3f2ee;stroke:#898781}.hw{fill:#fbe9e1;stroke:#eb6834}.ui{fill:#e8f0fb;stroke:#2a78d6}
.ol{fill:none;stroke:#898781;stroke-dasharray:5 4}.sum{fill:#fcfcfb;stroke:#52514e}
.ar{stroke:#52514e}.ah{fill:#52514e}.ph{stroke:#eb6834}.phh{fill:#eb6834}.sy{stroke:#2a78d6}.syh{fill:#2a78d6}
@media (prefers-color-scheme:dark){
.bg{fill:#1a1a19}.t{fill:#f0efec}.s{fill:#c3c2b7}.box{fill:#262624;stroke:#6b6a65}
.hw{fill:#35211a;stroke:#d95926}.ui{fill:#1d2a3b;stroke:#3987e5}.ol{stroke:#6b6a65}.sum{fill:#1a1a19;stroke:#c3c2b7}
.ar{stroke:#c3c2b7}.ah{fill:#c3c2b7}.ph{stroke:#d95926}.phh{fill:#d95926}.sy{stroke:#3987e5}.syh{fill:#3987e5}}
text{font-family:system-ui,-apple-system,"Segoe UI",sans-serif}
</style>"""

W, H = 1100, 760
o = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" role="img" '
     'aria-label="Control system block diagram: reference input, setpoint ramps, left and right wheel speed loops '
     'with feedforward, and the left-right wheel-sync loop">', STYLE, f'<rect class="bg" width="{W}" height="{H}" rx="8"/>',
     '<text class="t" x="24" y="30" font-size="15" font-weight="600">Control system: wheel speed loops and left-right sync loop</text>',
     '<text class="s" x="24" y="49" font-size="12">From controlStep() in control.cpp, run every 10 ms (100 Hz). '
     'Speeds in encoder ticks/s, wheel travel in ticks, motor command in PWM (−255…255)</text>']
A = o.append


def text(x, y, t, cls="s", size=11, anchor="start", weight=None):
    w = f' font-weight="{weight}"' if weight else ""
    A(f'<text class="{cls}" x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}"{w}>{t}</text>')


def box(x0, y0, x1, y1, title, lines=(), cls="box"):
    A(f'<rect class="{cls}" x="{x0}" y="{y0}" width="{x1-x0}" height="{y1-y0}" rx="6" stroke-width="1.2"/>')
    y = (y0 + y1) / 2 - len(lines) * 7.5 + 4
    text((x0 + x1) / 2, y, title, "t", 12, "middle", 600)
    for ln in lines:
        y += 15
        text((x0 + x1) / 2, y, ln, "s", 10.5, "middle")


def arrow(pts, label=None, at=None, cls="ar", anchor="middle"):
    head = {"ar": "ah", "ph": "phh", "sy": "syh"}[cls]
    A(f'<polyline class="{cls}" fill="none" stroke-width="1.6" points="{" ".join(f"{x},{y}" for x, y in pts)}"/>')
    (xa, ya), (xb, yb) = pts[-2], pts[-1]
    if xa == xb:
        s = 1 if yb > ya else -1
        tri = f"{xb},{yb} {xb-4.5},{yb-8*s} {xb+4.5},{yb-8*s}"
    else:
        s = 1 if xb > xa else -1
        tri = f"{xb},{yb} {xb-8*s},{yb-4.5} {xb-8*s},{yb+4.5}"
    A(f'<polygon class="{head}" points="{tri}"/>')
    if label:
        text(at[0], at[1], label, "m", 10.5, anchor)


R = 12  # summing junction radius


def summer(x, y, signs):
    """signs: dict side -> '+' / '−' for the inputs (side in 'l', 't', 'b', 'r')."""
    A(f'<circle class="sum" cx="{x}" cy="{y}" r="{R}" stroke-width="1.4"/>')
    text(x, y + 4, "Σ", "t", 11, "middle", 600)
    pos = {"l": (x - R - 7, y - 6), "t": (x + 8, y - R - 4), "b": (x + 8, y + R + 12), "r": (x + R + 4, y - 6)}
    for side, sg in signs.items():
        px, py = pos[side]
        text(px, py, sg, "t", 12, "middle" if side in "tb" else "middle", 700)


# ---------------- reference path (left column) ----------------
CX = 99
box(24, 68, 174, 118, "Reference input", ["speed, turn  (−255…255)"], "ui")
A('<rect class="ol" x="214" y="68" width="300" height="50" rx="6" stroke-width="1.2"/>')
text(364, 88, "Outer loop (behavior.cpp) sets the turn", "t", 12, "middle", 600)
text(364, 104, "AUTO: steer to lane · MANUAL: gyro heading hold", "s", 10.5, "middle")
arrow([(214, 93), (174, 93)], "turn", (194, 87))
box(24, 158, 174, 200, "Scale", ["× MAX_TPS / 255"])
arrow([(CX, 118), (CX, 158)])
box(24, 240, 174, 300, "Setpoint ramps", ["speed ≤ 3000 ticks/s²", "turn ≤ 20000 ticks/s²"])
arrow([(CX, 200), (CX, 240)], "ticks/s", (CX + 6, 224), anchor="start")
box(24, 405, 174, 495, "Mixer", ["tgtL = S + T", "tgtR = S − T"])
arrow([(CX, 300), (CX, 405)], "S, T", (CX + 6, 356), anchor="start")

# rows
YL, YS, YR = 330, 440, 610
# ---------------- left wheel loop ----------------
def wheel_row(y, side, corr_sign, vel_from):
    """vel_from: 'below' (left row) or 'above' (right row); feedforward box on the outer side."""
    out_dir = -1 if vel_from == "below" else 1          # direction of the outer side (up for left row)
    summer(240, y, {"l": "+", "b" if vel_from == "below" else "t": corr_sign})
    summer(320, y, {"l": "+", "b" if vel_from == "below" else "t": "−"})
    arrow([(252, y), (308, y)])
    text(280, y - 8, f"tgt{side}", "m", 10.5, "middle")
    box(360, y - 25, 500, y + 25, f"Wheel speed PID ({side})", ["kp 0.15 · ki 1.0 · kd 0.002", "i-zone 250 · I ≤ ±120"])
    arrow([(332, y), (360, y)], "e", (346, y - 6))
    # feedforward branch from the setpoint
    fy = y + out_dir * 60
    box(360, fy - 20, 500, fy + 20, "Feedforward", [f"tgt{side} / MAX_TPS × 255"])
    A(f'<circle class="ah" cx="290" cy="{y}" r="3"/>')
    arrow([(290, y), (290, fy), (360, fy)])
    summer(540, y, {"l": "+", "t" if out_dir < 0 else "b": "+"})
    arrow([(500, fy), (540, fy), (540, y + out_dir * R)])
    arrow([(500, y), (528, y)])
    box(575, y - 20, 650, y + 20, "Limit", ["±255"])
    arrow([(552, y), (575, y)])
    box(690, y - 25, 830, y + 25, f"Motor + wheel {side}", ["DRV8838, 20 kHz PWM"], "hw")
    arrow([(650, y), (690, y)], "PWM", (670, y - 6), cls="ph")
    box(865, y - 25, 985, y + 25, f"Encoder {side}", ["PCNT 4×, 1440 /turn"], "hw")
    arrow([(830, y), (865, y)], cls="ph")
    # speed estimate between this row and the sync row
    sy = y + (60 if vel_from == "below" else -60)
    box(690, sy - 18, 830, sy + 18, "Speed estimate", ["Δticks / 10 ms, EMA α 0.3"])
    arrow([(925, y + (25 if vel_from == "below" else -25)), (925, sy), (830, sy)], f"pos{side}", (931, (y + sy) / 2 + 8), anchor="start")
    arrow([(690, sy), (320, sy), (320, y + (R if vel_from == "below" else -R))], f"vel{side}", (500, sy - 6))


wheel_row(YL, "L", "−", "below")
wheel_row(YR, "R", "+", "above")

# mixer outputs to the rows and the integrator
arrow([(174, 422), (200, 422), (200, YL), (228, YL)])
arrow([(174, 478), (210, 478), (210, YR), (228, YR)])

# ---------------- sync loop ----------------
box(860, YS - 18, 990, YS + 18, "Expected L − R", ["∫ (tgtL − tgtR) dt"])
arrow([(174, YS), (860, YS)], "tgtL − tgtR", (600, YS - 6), cls="sy")
summer(1030, YS, {"l": "−", "t": "+", "r": "−"})
arrow([(990, YS), (1018, YS)], cls="sy")
arrow([(985, YL), (1030, YL), (1030, YS - R)], "posL", (1036, YL + 50), cls="sy", anchor="start")
arrow([(985, YR), (1070, YR), (1070, YS), (1042, YS)], "posR", (1036, YR - 50), cls="sy", anchor="start")
box(480, 468, 640, 508, "Wheel-sync PID", ["sp 12 · si 1 · ≤ ±30% MAX_TPS"])
arrow([(1030, YS + R), (1030, 488), (640, 488)], "sync error", (835, 482), cls="sy")
A(f'<circle class="syh" cx="240" cy="488" r="3"/>')
arrow([(480, 488), (240, 488), (240, YL + R)], "corr", (300, 482), cls="sy")
arrow([(240, 488), (240, YR - R)], cls="sy")

# ---------------- legend ----------------
lx, ly = 24, 735
for t, cls, dash in (("speed loop signal", "ar", ""), ("sync loop signal", "sy", ""),
                     ("physical / PWM", "ph", ""), ("outer loop (behavior.cpp)", "ar", ' stroke-dasharray="5 4"')):
    A(f'<line class="{cls}" x1="{lx}" x2="{lx+24}" y1="{ly}" y2="{ly}" stroke-width="2"{dash}/>')
    text(lx + 30, ly + 4, t, "s", 12)
    lx += 30 + 6.8 * len(t) + 30
A("</svg>")
open(OUT, "w", encoding="utf-8").write("\n".join(o))
print("wrote", OUT)
