"""Writes the lens color shading table (acc.lsc) of main/tuning/ov5647.json.

Without it the middle of the picture is green and the edges are pink. The coefficients were measured on
2026-12-27 on a white ceiling with the camera at 1920x1080, linear gamma and no color matrix:
ln(R/G) and ln(B/G) = const + a * r^2 + b * r^4, r = distance from the middle in 1000 pixels.
Brightness falloff is not corrected. Another lens or sensor mode needs new coefficients.
"""
import json
import math
import pathlib
import re

RED = (0.2257, -0.0650)
BLUE = (0.2182, -0.0787)
WIDTH, HEIGHT = 1920, 1080
GRID = 64       # pixels between two table entries, fixed by the ISP

FILE = pathlib.Path(__file__).parent.parent / "main" / "tuning" / "ov5647.json"


def gains(a, b):
    def shading(x, y):
        r2 = ((x - WIDTH / 2) ** 2 + (y - HEIGHT / 2) ** 2) / 1e6
        return math.exp(a * r2 + b * r2 * r2)

    columns, rows = (WIDTH - 1) // GRID + 2, (HEIGHT - 1) // GRID + 2
    top = shading(0, 0)     # the corners keep a gain of 1
    return [round(max(1.0, top / shading(min(i * GRID, WIDTH), min(j * GRID, HEIGHT))), 4)
            for j in range(rows) for i in range(columns)]


red, blue = gains(*RED), gains(*BLUE)
config = json.loads(FILE.read_text(encoding="utf-8"))
config["OV5647"]["acc"]["lsc"] = {
    "model": 0,
    "img_w": WIDTH,
    "img_h": HEIGHT,
    "lsc_tbl_size": len(red),
    "table": [{
        "ct": 5000,
        "calibrations_r_tbl": red,
        "calibrations_gr_tbl": [1.0] * len(red),
        "calibrations_gb_tbl": [1.0] * len(red),
        "calibrations_b_tbl": blue,
    }],
}
text = json.dumps(config, indent=4)
# Keep lists of numbers on one line
text = re.sub(r"\[[\d\s.,-]+\]", lambda m: "[" + ", ".join(m[0][1:-1].replace(",", " ").split()) + "]", text)
FILE.write_text(text + "\n", encoding="utf-8", newline="\n")
print(f"{len(red)} entries, red gain up to {max(red)}, blue gain up to {max(blue)}")
