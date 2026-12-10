#!/usr/bin/env python3
"""Block diagrams of the HSA-UMI system in the style of amberhandal.com's Watchdog diagram (Lucid-like: pastel
group boxes with a solid label tab, solid pill nodes with white bold text, 5 px colour arrows with bold labels)."""
import pathlib

FONT = "Inter, 'Helvetica Neue', Helvetica, Arial, sans-serif"
C = {  # stroke / tab colour, pastel fill, arrow/dark text colour
    "purple": ("#635dff", "#dedeff", "#635dff"),
    "blue":   ("#1071e5", "#cfe4ff", "#1071e5"),
    "green":  ("#54c45e", "#c3f7c8", "#008a0e"),
    "teal":   ("#00c2a8", "#b8f5ed", "#008573"),
    "orange": ("#f28c28", "#ffe3c4", "#c45f00"),
    "gray":   ("#3a414a", "#e7e9ec", "#3a414a"),
}

class D:
    def __init__(self, w, h):
        self.w, self.h, self.b = w, h, []
    def group(self, x, y, w, h, col, label, tab_w=None):
        s, f, _ = C[col]
        tw = tab_w or (len(label) * 11 + 28)
        self.b.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="6" fill="{f}" stroke="{s}" stroke-width="2"/>')
        self.b.append(f'<rect x="{x}" y="{y-56}" width="{tw}" height="44" rx="6" fill="{s}"/>')
        self.b.append(f'<text x="{x+14}" y="{y-26}" font-family="{FONT}" font-size="20" font-weight="700" fill="#fff">{label}</text>')
    def pill(self, x, y, w, h, col, lines, size=20, text_col="#fff", solid=True):
        s, f, _ = C[col]
        fill = s if solid else "#fff"
        self.b.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{h/2}" fill="{fill}" stroke="{s}" stroke-width="2"/>')
        self.text(x + w / 2, y + h / 2, lines, size, text_col if solid else s)
    def box(self, x, y, w, h, col, lines, size=18):
        s, f, _ = C[col]
        self.b.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="6" fill="#fff" stroke="{s}" stroke-width="2"/>')
        self.text(x + w / 2, y + h / 2, lines, size, "#1d2126")
    def text(self, cx, cy, lines, size, col, weight=700, anchor="middle"):
        if isinstance(lines, str): lines = [lines]
        lines = [l.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;") for l in lines]
        lh = size * 1.25; y0 = cy - lh * (len(lines) - 1) / 2
        for i, l in enumerate(lines):
            self.b.append(f'<text x="{cx}" y="{y0 + i*lh + size*0.35:.1f}" text-anchor="{anchor}" font-family="{FONT}" font-size="{size}" font-weight="{weight}" fill="{col}">{l}</text>')
    def arrow(self, pts, col, label=None, lpos=None, both=False, size=18, lanchor="middle"):
        _, _, a = C[col]
        d = "M" + " L".join(f"{x} {y}" for x, y in pts)
        mid = f'marker-start="url(#head_{col}_s)"' if both else ""
        self.b.append(f'<path d="{d}" stroke="{a}" stroke-width="5" fill="none" stroke-linejoin="round" marker-end="url(#head_{col})" {mid}/>')
        if label:
            lx, ly = lpos
            self.text(lx, ly, label, size, a, anchor=lanchor)
    def save(self, path):
        heads = "".join(
            f'<marker id="head_{k}" markerWidth="4" markerHeight="4" refX="3" refY="2" orient="auto" markerUnits="strokeWidth"><path d="M0 0L4 2L0 4z" fill="{v[2]}"/></marker>'
            f'<marker id="head_{k}_s" markerWidth="4" markerHeight="4" refX="1" refY="2" orient="auto-start-reverse" markerUnits="strokeWidth"><path d="M0 0L4 2L0 4z" fill="{v[2]}"/></marker>'
            for k, v in C.items())
        svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.w}" height="{self.h}" viewBox="0 0 {self.w} {self.h}">'
               f'<defs>{heads}</defs><rect width="{self.w}" height="{self.h}" fill="#fff"/>'
               f'<rect x="1" y="1" width="{self.w-2}" height="{self.h-2}" rx="6" fill="none" stroke="#000" stroke-width="2"/>'
               + "".join(self.b) + "</svg>")
        pathlib.Path(path).write_text(svg)

OUT = pathlib.Path(__file__).parent

# ------------------------------------------------------------------ 1. system architecture
d = D(1700, 1100)
# Robot (gray), left top. All pills in a container share one size.
d.group(60, 130, 380, 330, "gray", "Franka arm")
d.pill(90, 160, 320, 76, "gray", "Joint torques")
d.pill(90, 256, 320, 76, "gray", "Joint states")
d.pill(90, 352, 320, 76, "gray", ["External wrench", "estimate (1 kHz)"])
# HSA wrist (orange), left bottom
d.group(60, 560, 380, 420, "orange", "HSA Wrist + Key")
d.pill(90, 590, 320, 76, "orange", ["6 HSA legs, ODrive", "motors on CAN (500 kbit)"])
d.pill(90, 686, 320, 76, "orange", ["Baseplate camera", "+ AprilTags: plate pose"])
d.pill(90, 782, 320, 76, "orange", ["Key-tip camera", "(Arducam OV9782)"])
d.pill(90, 878, 320, 76, "orange", "Brass key in the lock")
# Arm box (purple), centre top
d.group(600, 130, 460, 330, "purple", "Arm box: NUC (RT Linux, ROS 2 Humble)")
d.pill(630, 160, 400, 76, "purple", "libfranka (FCI)")
d.pill(630, 256, 400, 76, "purple", ["ros2_control: Cartesian", "impedance controller"])
d.pill(630, 352, 400, 76, "purple", "MoveIt home service")
# Laptop (blue), centre bottom
d.group(600, 560, 460, 420, "blue", "Laptop (ROS 2 Kilted)")
d.pill(630, 590, 190, 76, "blue", "Teleop", size=18)
d.pill(840, 590, 190, 76, "blue", "Recorder", size=18)
d.pill(630, 686, 190, 76, "blue", "Policy client", size=18)
d.pill(840, 686, 190, 76, "blue", "Wrist applier", size=18)
d.pill(630, 782, 400, 76, "blue", ["Wrist stack: ODrive bridge,", "state publisher, plate tracker"], size=18)
d.pill(630, 878, 190, 76, "blue", "Rollout ledger", size=18)
d.pill(840, 878, 190, 76, "blue", "Session tmux", size=18)
# Operator (teal) right bottom
d.group(1300, 760, 360, 220, "teal", "Operator")
d.pill(1320, 790, 320, 76, "teal", "SpaceMouse (6-DoF puck)", size=18)
d.pill(1320, 886, 320, 76, "teal", ["Keys: stages, save / fail,", "ledger s / f / p"], size=18)
# GPU server (green) right top
d.group(1300, 130, 360, 490, "green", "GPU Server")
d.box(1320, 160, 320, 240, "green", "")
d.text(1480, 190, "Inference container", 20, "#1d2126")
d.pill(1330, 215, 300, 76, "green", ["Diffusion policy π(A | O; θ)"], size=17)
d.pill(1330, 311, 300, 76, "green", ["API server: /predict_cartesian"], size=17)
d.pill(1320, 430, 320, 76, "green", "Training (hsa_umi tasks)", size=18)
d.pill(1320, 526, 320, 76, "green", "Checkpoints + datasets", size=18)
# arrows: routed so no arrow or label crosses a box or a tab
d.arrow([(440, 294), (600, 294)], "gray", "FCI, 1 kHz", (520, 270), both=True)
d.arrow([(960, 460), (960, 560)], "purple", "USB Ethernet, CycloneDDS", (940, 484), both=True, lanchor="end")
d.arrow([(440, 628), (600, 628)], "orange", "CAN", (520, 606), both=True)
d.arrow([(440, 724), (600, 724)], "orange", "USB", (520, 702))
d.arrow([(440, 820), (600, 820)], "orange", "USB", (520, 798))
d.arrow([(1300, 828), (1060, 828)], "teal", "USB / keyboard", (1180, 806), size=16)
d.arrow([(1060, 724), (1100, 724), (1100, 349), (1300, 349)], "green", ["HTTP over ssh tunnel:", "observations → action chunks"], (1168, 300), size=15, both=True)
d.arrow([(250, 460), (250, 560)], "gray")
d.text(850, 60, "HSA-UMI SYSTEM", 30, "#1d2126")
d.text(850, 1040, "Demos: teleop → recorder.   Rollouts: policy client ↔ GPU server, wrist applier sets the HSA level, ledger logs each trial.", 17, "#3a414a", weight=400)
d.save(OUT / "system_architecture.svg")

# ------------------------------------------------------------------ 2. data and training pipeline
d = D(1700, 1000)
d.text(850, 60, "DATA AND TRAINING PIPELINE", 30, "#1d2126")
d.group(60, 160, 400, 740, "blue", "Recording (10 Hz steps)")
y = 190
for lines in (["Key-tip camera image", "640×480 RGB"], ["TCP pose from TF", "(hsa_tcp in fr3_link0)"], ["External wrench", "1 kHz → 100 Hz, base frame"],
              ["Wrist state: 14 fields × 6", "(angle, current, temp, …)"], ["Plate pose + visibility", "(AprilTags)"], ["Wrist level + stage keys", "(align, insert, hold, turn, push)"],
              ["Action: teleop TCP target", "+ wrist level"]):
    d.pill(90, y, 340, 76, "blue", lines, size=17); y += 96
d.group(560, 160, 360, 740, "teal", "Store (per demo set)")
d.pill(590, 190, 300, 76, "teal", ["replay_buffer.zarr", "(all demos, 10 Hz)"], size=17)
d.pill(590, 286, 300, 76, "teal", ["episodes/*.json sidecars:", "outcome, condition, stages"], size=17)
d.pill(590, 382, 300, 76, "teal", ["bags/session_NN", "(1 kHz wrench, TF, targets)"], size=17)
d.pill(590, 500, 300, 76, "teal", ["export_dataset --zip:", "successes only"], size=17)
d.pill(590, 596, 300, 56, "teal", "<set>.zarr.zip", size=17)
d.pill(590, 700, 300, 76, "teal", ["eval/<ckpt>/ledger.csv", "+ bags/r_NN per trial"], size=17)
d.pill(590, 796, 300, 76, "teal", ["figure_data/ CSV tables", "(build_figure_data.py)"], size=17)
d.group(1000, 160, 300, 540, "green", "GPU Server")
d.pill(1020, 190, 260, 76, "green", ["train_policy.sh", "hsa_umi_<task> config"], size=16)
d.pill(1020, 286, 260, 96, "green", ["Diffusion UNet +", "ResNet-18 image encoder,", "force / wrist inputs"], size=16)
d.pill(1020, 402, 260, 76, "green", ["checkpoints", "every 5 epochs"], size=16)
d.pill(1020, 498, 260, 76, "green", ["serve_policy.sh", "one port per checkpoint"], size=16)
d.pill(1020, 594, 260, 76, "green", ["wandb: train / val loss"], size=16)
d.group(1440, 160, 240, 540, "purple", "Rollout")
d.pill(1460, 190, 200, 96, "purple", ["policy client:", "obs → chunk, 100 Hz", "interpolation"], size=16)
d.pill(1460, 306, 200, 76, "purple", ["wrist applier:", "level per chunk"], size=16)
d.pill(1460, 402, 200, 76, "purple", ["start-pose gate", "5 mm / 2°"], size=16)
d.pill(1460, 498, 200, 76, "purple", ["ledger: s / f,", "time, stalls"], size=16)
d.pill(1460, 594, 200, 76, "purple", ["trial bag r_NN"], size=16)
d.arrow([(460, 420), (560, 420)], "blue", "recorder", (510, 398), size=16)
d.arrow([(740, 460), (740, 500)], "teal")
d.arrow([(740, 652), (740, 700)], "teal")
d.arrow([(740, 772), (740, 796)], "teal")
d.arrow([(890, 624), (950, 624), (950, 228), (1000, 228)], "teal", "rsync", (985, 440), size=15)
d.arrow([(1150, 266), (1150, 286)], "green"); d.arrow([(1150, 382), (1150, 402)], "green"); d.arrow([(1150, 478), (1150, 498)], "green")
d.arrow([(1280, 536), (1340, 536), (1340, 238), (1460, 238)], "green", ["HTTP via", "ssh tunnel"], (1400, 300), size=15)
d.arrow([(1460, 632), (1370, 632), (1370, 760), (890, 760)], "purple", "ledger + bags back into the demo set's eval/ folder", (1130, 790), size=16)
d.text(850, 950, "One demo set folder = one training distribution. A checkpoint is always rolled out against the set it was trained on (camera settings, condition, home).", 17, "#3a414a", weight=400)
d.save(OUT / "data_pipeline.svg")

# ------------------------------------------------------------------ 3. policy workflow
d = D(1700, 340)
d.text(850, 60, "POLICY WORKFLOW", 30, "#1d2126")
steps = [("1", ["Station", "bringup"], "purple"),
         ("2", "Home", "purple"),
         ("3", ["Record", "80-120 demos"], "blue"),
         ("4", "Export", "teal"),
         ("5", "Train", "green"),
         ("6", "Serve", "green"),
         ("7", "Roll out", "purple")]
pw, gap, x0, y = 196, 36, 68, 110
for i, (n, title, col) in enumerate(steps):
    x = x0 + i * (pw + gap)
    d.pill(x + pw / 2 - 28, y, 56, 56, col, n, size=22)
    d.pill(x, y + 76, pw, 76, col, title, size=20)
    if i < len(steps) - 1: d.arrow([(x + pw + 4, y + 114), (x + pw + gap - 4, y + 114)], col)
d.text(850, 305, "Repeat 3-7 per wrist condition (scheduled, stiff, soft).", 17, "#3a414a", weight=400)
d.save(OUT / "policy_workflow.svg")
print("wrote", [p.name for p in OUT.glob("*.svg")])
