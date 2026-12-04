"""Writes dpu_pe.drawio and its PNG preview: a processing element with its inputs, outputs, operand
multiplexers, ALU and accumulator (rtl/dpu_pe.sv).

An existing dpu_pe.drawio is never overwritten, so edits made in draw.io are safe.
"""
import os

from PIL import Image, ImageDraw

from make_csr_figures import to_diagram, to_png
from make_isa_figures import FLG, OPC, VAL, font

HERE = os.path.dirname(os.path.abspath(__file__))
AREA = ("#fbfaff", "#9673a6")
SCALE = 3

BOUNDARY = (150, 60, 690, 310, "", AREA, 13)
MUXES = [(200, 80, 80, 100, "MUX", FLG, 15), (200, 240, 80, 100, "MUX", FLG, 15)]
BLOCKS = [
    (390, 90, 160, 240, "ALU\n\nadd\nsubtract\nmultiply", OPC, 16),
    (640, 220, 150, 100, "Accumulator\n48 bit", VAL, 16),
]

ARROWS = [  # points, arrow at the start too
    ([(20, 105), (200, 105)], False),                   # a_el
    ([(20, 155), (200, 155)], False),                   # red_a
    ([(20, 265), (200, 265)], False),                   # b_el
    ([(20, 315), (200, 315)], False),                   # red_b
    ([(280, 130), (390, 130)], False),
    ([(280, 290), (390, 290)], False),
    ([(240, 30), (240, 90)], False),                    # red_en
    ([(240, 400), (240, 330)], False),                  # red_en
    ([(440, 30), (440, 90)], False),                    # alu_op
    ([(510, 30), (510, 90)], False),                    # lane_ok
    ([(550, 150), (940, 150)], False),                  # alu_out
    ([(550, 270), (640, 270)], False),
    ([(790, 270), (940, 270)], False),                  # acc
    ([(715, 400), (715, 320)], False),                  # acc_load, acc_add
]

TEXTS = [   # x, y, w, h, label, font size, bold
    (20, 85, 100, 18, "a_el (16)", 13, False),
    (20, 135, 100, 18, "red_a (48)", 13, False),
    (20, 245, 100, 18, "b_el (16)", 13, False),
    (20, 295, 100, 18, "red_b (48)", 13, False),
    (244, 28, 70, 18, "red_en", 13, False),
    (244, 386, 70, 18, "red_en", 13, False),
    (444, 28, 60, 18, "alu_op", 13, False),
    (514, 28, 70, 18, "lane_ok", 13, False),
    (845, 130, 110, 18, "alu_out (16)", 13, False),
    (848, 250, 90, 18, "acc (48)", 13, False),
    (719, 386, 150, 18, "acc_load, acc_add", 13, False),
    (355, 340, 230, 20, "Processing element", 16, True),
]

WIDTH, HEIGHT = 960, 420


def drawio():
    xml = to_diagram("dpu-pe", "Processing element",
                     ([BOUNDARY] + MUXES + BLOCKS, TEXTS, ARROWS, WIDTH, HEIGHT))
    lines = xml.split("\n")
    for i, line in enumerate(lines):
        if 'value="MUX"' in line:
            lines[i] = line.replace('style="rounded=0;',
                                    'style="shape=trapezoid;direction=south;perimeter=trapezoidPerimeter;'
                                    'size=0.2;fixedSize=0;')
    return '<mxfile host="app.diagrams.net" pages="1">\n' + "\n".join(lines) + "\n</mxfile>\n"


def png(path):
    to_png(([BOUNDARY] + BLOCKS, TEXTS, ARROWS, WIDTH, HEIGHT), path, SCALE)
    image = Image.open(path)
    draw = ImageDraw.Draw(image)
    for x, y, w, h, label, (fill, line), size in MUXES:
        corners = [(x, y), (x + w, y + 0.2 * h), (x + w, y + 0.8 * h), (x, y + h)]
        draw.polygon([(a * SCALE, b * SCALE) for a, b in corners], fill=fill, outline=line, width=SCALE)
        draw.text(((x + w / 2) * SCALE, (y + h / 2) * SCALE), label, font=font(size * SCALE, True), fill="black",
                  anchor="mm")
    image.save(path)


if __name__ == "__main__":
    path = os.path.join(HERE, "dpu_pe.drawio")
    if os.path.exists(path):
        raise SystemExit("dpu_pe.drawio exists; delete it first to generate it again")
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(drawio())
    png(os.path.join(HERE, "dpu_pe.png"))
    print("written", path)
