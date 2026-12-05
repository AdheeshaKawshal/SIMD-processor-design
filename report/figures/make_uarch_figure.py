"""Writes microarchitecture.drawio and its PNG preview. Connections follow rtl/SIMD_wrapper.sv.

An existing microarchitecture.drawio is never overwritten, so edits made in draw.io are safe.
"""
import os

from PIL import Image, ImageDraw

from make_csr_figures import to_diagram as base_diagram
from make_isa_figures import DSC, FLG, HDR, OPC, RSV, VAL, font

HERE = os.path.dirname(os.path.abspath(__file__))
PLAIN = ("#ffffff", "#666666")
AREA = ("#fbfaff", "#9673a6")
WIDTH, HEIGHT = 1530, 950

BOXES = [   # x, y, w, h, label, colour, font size
    # containers and their titles
    (150, 540, 920, 380, "", AREA, 13),
    (150, 540, 920, 28, "memory_design", HDR, 14),
    (1190, 320, 320, 600, "", AREA, 13),
    (1190, 320, 320, 28, "DPU", HDR, 14),
    # outside the processor
    (10, 90, 100, 130, "ARM\nCortex-A9", RSV, 13),
    (10, 330, 100, 120, "AXI DMA\nregisters\n(AXI4-Lite)", RSV, 13),
    (10, 595, 100, 60, "Read\nDMA A", RSV, 13),
    (10, 705, 100, 60, "Read\nDMA B", RSV, 13),
    (10, 825, 100, 60, "Write\nDMA", RSV, 13),
    # control
    (150, 90, 180, 130, "host_interface\n\nAXI4-Lite slave\nCSRs\ninstruction memory\n(block RAM 512 x 32)", DSC, 13),
    (480, 90, 220, 130, "decoder\n\nprogram counter\nfetch and decode\nsequencing FSM", OPC, 13),
    (850, 90, 220, 130, "desc_table\n\n16 descriptors\naddress, shape, stride\nstatus bits", VAL, 13),
    (150, 330, 180, 120, "3 x\naxil_dma_cfg_master\n\nA, B, write", FLG, 13),
    (480, 330, 220, 120, "AGU\n\nDMA issue\ntile sequencing\nfootprint unit", OPC, 13),
    (850, 330, 220, 120, "DFU\n\nhazard checks\nBRAM address generation\ndata fetching", OPC, 13),
    # memory subsystem
    (180, 595, 170, 60, "stream_upsizer\n64 to 256 bit", DSC, 13),
    (180, 705, 170, 60, "stream_upsizer\n64 to 256 bit", DSC, 13),
    (180, 825, 170, 60, "stream_downsizer\n256 to 64 bit", DSC, 13),
    (560, 595, 300, 60, "Input buffer A\nblock RAM 1024 x 256 bit", VAL, 13),
    (560, 705, 300, 60, "Input buffer B\nblock RAM 1024 x 256 bit", VAL, 13),
    (560, 825, 300, 60, "Output buffer\nblock RAM 1024 x 256 bit", VAL, 13),
    # datapath
    (1220, 370, 260, 80, "dpu_controller\ncontrol signals for all PEs", OPC, 13),
    (1220, 580, 260, 190, "16 x dpu_pe\n\nadd, subtract\n16 x 16 multiply\n48-bit accumulator\n\n"
                          "adders reused for the\ndot product reduction", FLG, 13),
    (1220, 825, 260, 60, "Rounding and\noutput register", DSC, 13),
    (1220, 495, 260, 60, "Input register\ndata and control", DSC, 13),
]

ARROWS = [  # points, arrow at the start too, wide (data path)
    # host and control
    ([(110, 155), (150, 155)], True, False),
    ([(330, 115), (480, 115)], False, False),
    ([(480, 160), (330, 160)], False, False),
    ([(330, 200), (480, 200)], True, False),
    ([(700, 120), (850, 120)], False, False),
    ([(850, 185), (700, 185)], False, False),
    ([(560, 220), (560, 330)], True, False),
    ([(660, 220), (660, 262), (890, 262), (890, 330)], True, False),
    ([(680, 330), (680, 300), (790, 300), (790, 208), (850, 208)], True, False),
    ([(1000, 330), (1000, 220)], True, False),
    ([(850, 390), (700, 390)], True, False),
    ([(480, 360), (330, 360)], False, False),
    ([(330, 425), (480, 425)], False, False),
    ([(250, 330), (250, 262), (500, 262), (500, 220)], False, False),
    ([(150, 390), (110, 390)], True, False),
    ([(570, 450), (570, 540)], True, False),
    ([(960, 450), (960, 540)], True, False),
    # DFU and DPU
    ([(1070, 400), (1220, 400)], True, False),
    ([(1070, 435), (1175, 435), (1175, 507), (1220, 507)], False, False),
    ([(1350, 450), (1350, 495)], False, False),
    # data path
    ([(110, 625), (180, 625)], False, True),
    ([(110, 735), (180, 735)], False, True),
    ([(180, 855), (110, 855)], False, True),
    ([(350, 625), (560, 625)], False, True),
    ([(350, 735), (560, 735)], False, True),
    ([(560, 855), (350, 855)], False, True),
    ([(860, 625), (1120, 625), (1120, 525), (1220, 525)], False, True),
    ([(860, 735), (1145, 735), (1145, 545), (1220, 545)], False, True),
    ([(1350, 555), (1350, 580)], False, True),
    ([(1480, 525), (1497, 525), (1497, 855), (1480, 855)], False, True),
    ([(1350, 770), (1350, 825)], False, True),
    ([(1220, 855), (860, 855)], False, True),
]

TEXTS = [   # x, y, w, h, label, font size, bold
    (365, 14, 800, 28, "Micro-architecture of the SIMD processor", 20, True),
    (330, 80, 150, 32, "start, go,\ninstruction count", 11, False),
    (330, 142, 150, 16, "status, PC, error", 11, False),
    (330, 182, 150, 16, "instruction fetch", 11, False),
    (700, 102, 150, 16, "descriptor writes", 11, False),
    (700, 167, 150, 16, "WAIT status", 11, False),
    (562, 270, 96, 30, "shapes,\nload / store", 11, False),
    (680, 244, 100, 16, "compute", 11, False),
    (686, 303, 104, 30, "read, update\ndescriptors", 11, False),
    (1005, 238, 100, 44, "look up,\nstart,\ndone", 11, False),
    (704, 394, 142, 30, "result size,\nbusy buffers", 11, False),
    (332, 326, 146, 30, "start, address,\nlength in bytes", 11, False),
    (332, 429, 146, 16, "done", 11, False),
    (262, 244, 120, 16, "DMA error", 11, False),
    (420, 476, 146, 44, "start, base,\nlength /\ndone", 11, False),
    (966, 476, 100, 44, "addresses /\nwords\nloaded", 11, False),
    (1074, 364, 114, 32, "valid, op /\nout_valid", 11, False),
    (1072, 440, 100, 58, "lane mask,\nA load,\nscalar A,\ngather lane", 11, False),
    (1354, 456, 140, 30, "ALU operation,\naccumulate, reduce", 11, False),
    (1355, 785, 138, 30, "gather path\n(MTRANS)", 11, False),
    (112, 606, 66, 16, "64", 11, False),
    (112, 716, 66, 16, "64", 11, False),
    (112, 836, 66, 16, "64", 11, False),
    (420, 606, 80, 16, "256", 11, False),
    (420, 716, 80, 16, "256", 11, False),
    (420, 836, 80, 16, "256", 11, False),
    (1074, 606, 56, 16, "A: 256", 11, False),
    (1074, 740, 56, 16, "B: 256", 11, False),
    (1080, 836, 100, 16, "result: 256", 11, False),
    (150, 925, 920, 18, "thick arrows: data      thin arrows: control, status and addresses", 11, False),
]


def to_diagram():
    thin = [(points, both) for points, both, wide in ARROWS if not wide]
    wide = [(points, both) for points, both, is_wide in ARROWS if is_wide]
    page = (BOXES, TEXTS, thin + wide, WIDTH, HEIGHT)
    xml = base_diagram("uarch", "Micro-architecture", page)
    cells = xml.split("\n")
    edges = [i for i, line in enumerate(cells) if 'edge="1"' in line]
    for i in edges[len(thin):]:
        cells[i] = cells[i].replace('style="html=1;', 'style="html=1;strokeWidth=3;')
    return "\n".join(cells)


def to_png(path, scale=2):
    image = Image.new("RGB", (WIDTH * scale, HEIGHT * scale), "white")
    draw = ImageDraw.Draw(image)

    def centred(x, y, w, h, label, size, bold=False):
        if label:
            draw.multiline_text(((x + w / 2) * scale, (y + h / 2) * scale), label, font=font(size * scale, bold),
                                fill="black", anchor="mm", align="center", spacing=3 * scale)

    for x, y, w, h, label, (fill, line), size in BOXES:
        draw.rectangle([x * scale, y * scale, (x + w) * scale, (y + h) * scale], fill=fill, outline=line,
                       width=scale)
        centred(x, y, w, h, label, size)

    def head(tip, tail, length):
        dx, dy = tip[0] - tail[0], tip[1] - tail[1]
        n = (dx * dx + dy * dy) ** 0.5
        ux, uy = dx / n, dy / n
        half = length * 0.55
        corners = [tip, (tip[0] - length * ux - half * uy, tip[1] - length * uy + half * ux),
                   (tip[0] - length * ux + half * uy, tip[1] - length * uy - half * ux)]
        draw.polygon([(x * scale, y * scale) for x, y in corners], fill="black")

    for points, both, wide in ARROWS:
        draw.line([(x * scale, y * scale) for x, y in points], fill="black", width=(3 if wide else 1) * scale)
        length = 12 if wide else 9
        head(points[-1], points[-2], length)
        if both:
            head(points[0], points[1], length)
    for x, y, w, h, label, size, bold in TEXTS:
        centred(x, y, w, h, label, size, bold)
    image.save(path)


if __name__ == "__main__":
    path = os.path.join(HERE, "microarchitecture.drawio")
    if os.path.exists(path):
        raise SystemExit("microarchitecture.drawio exists; delete it first to generate it again")
    xml = f'<mxfile host="app.diagrams.net" pages="1">\n{to_diagram()}\n</mxfile>\n'
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(xml)
    to_png(os.path.join(HERE, "microarchitecture.png"))
    print("written", path)
