"""Adds two CSR pages to isa.drawio and writes their PNG previews.

Only the two CSR pages are added (or replaced when run again); every other page of isa.drawio, including
edits made in draw.io, is left as it is. Source of the register contents: rtl/SIMD_wrapper.sv.
"""
import os
import re
from xml.sax.saxutils import quoteattr

from PIL import ImageDraw, Image

from make_isa_figures import DSC, FLG, HDR, OPC, RSV, VAL, font

HERE = os.path.dirname(os.path.abspath(__file__))
PLAIN = ("#ffffff", "#666666")


def page_architecture():
    boxes = [   # x, y, w, h, label, colour, font size
        (620, 55, 330, 495, "", ("#fbfaff", "#9673a6"), 13),
        (620, 55, 330, 30, "Control and status registers", HDR, 14),
        (20, 300, 130, 120, "ARM\nCortex-A9\n(PS)", PLAIN, 14),
        (210, 300, 150, 120, "AXI4-Lite\nslave interface", DSC, 14),
        (420, 300, 140, 120, "Address\ndecoder\n\n[15:11] block\n[10:2] word", FLG, 13),
        (420, 470, 140, 80, "Read data\nmultiplexer", FLG, 13),
        (640, 100, 290, 56, "PROC_CTRL  0x80  (write)\nSTART, GO, CLR_ERR", OPC, 13),
        (640, 168, 290, 52, "PROC_INST_COUNT  0x88  (read/write)", VAL, 13),
        (640, 232, 290, 70, "PROC_STATUS  0x84\nPROC_PC  0x8C\nPROC_ERR_CODE  0x90   (read only)", VAL, 13),
        (640, 330, 290, 52, "DMA status  0x24, 0x28, 0x30", RSV, 13),
        (640, 396, 290, 52, "Debug status  0x2C", RSV, 13),
        (640, 462, 290, 62, "Stream A capture  0x40 - 0x5C\n(first 8 beats)", RSV, 13),
        (620, 590, 330, 80, "Instruction memory  32 x 32 bit\n0x800 - 0x87C", DSC, 14),
        (1100, 100, 170, 202, "Instruction\ndecoder", HDR, 14),
        (1100, 330, 170, 52, "DMA configuration\nmasters", PLAIN, 12),
        (1100, 396, 170, 52, "Internal handshake\nsignals", PLAIN, 12),
        (1100, 462, 170, 62, "AXI4-Stream\ninput A", PLAIN, 12),
    ]
    arrows = [  # points, arrow at the start too
        ([(150, 360), (210, 360)], True),
        ([(360, 330), (420, 330)], False),
        ([(560, 330), (592, 330), (592, 128), (640, 128)], False),
        ([(592, 194), (640, 194)], False),
        ([(560, 390), (592, 390), (592, 610), (620, 610)], False),
        ([(620, 510), (560, 510)], False),
        ([(620, 650), (490, 650), (490, 550)], False),
        ([(420, 510), (285, 510), (285, 420)], False),
        ([(930, 128), (1100, 128)], False),
        ([(930, 194), (1100, 194)], False),
        ([(1100, 267), (930, 267)], False),
        ([(1100, 356), (930, 356)], False),
        ([(1100, 422), (930, 422)], False),
        ([(1100, 493), (930, 493)], False),
        ([(1270, 200), (1310, 200), (1310, 630), (950, 630)], True),
    ]
    texts = [   # x, y, w, h, label, font size, bold
        (320, 10, 700, 28, "Control and status register (CSR) architecture", 20, True),
        (140, 335, 80, 20, "AXI4-Lite", 11, False),
        (355, 292, 70, 34, "address,\ndata", 11, False),
        (594, 106, 44, 18, "write", 11, False),
        (496, 590, 94, 36, "write\n(only if idle)", 11, False),
        (561, 515, 60, 18, "read", 11, False),
        (500, 655, 110, 18, "read back", 11, False),
        (290, 515, 100, 18, "read data", 11, False),
        (945, 106, 145, 18, "start, go, clr_err", 11, False),
        (945, 172, 145, 18, "inst_count", 11, False),
        (945, 228, 145, 34, "busy, done, error,\npc, err_code", 11, False),
        (945, 334, 145, 18, "raw status", 11, False),
        (945, 400, 145, 18, "snapshot", 11, False),
        (945, 471, 145, 18, "tdata[31:0]", 11, False),
        (1010, 636, 260, 18, "fetch: instr_addr, instr_data", 11, False),
    ]
    return boxes, texts, arrows, 1330, 700


def page_registers():
    left, total, height_row, step = 260, 1024, 46, 86
    full = [(31, 0, None, VAL, total)]

    def one(label):
        return [(31, 0, label, full[0][3], total)]

    rows = [    # name, offset / access, fields (high bit, low bit, label, colour, width in pixels)
        ("Address", "16-bit byte address",
         [(15, 11, "block: 0 = registers, 1 = instruction memory", OPC, 420), (10, 2, "word index", DSC, 454),
          (1, 0, "byte", RSV, 150)]),
        ("PROC_CTRL", "0x80   write, self-clearing",
         [(31, 4, "reserved", RSV, 624), (3, 3, "CLR_ERR", FLG, 100), (2, 2, "rsvd", RSV, 100),
          (1, 1, "GO", FLG, 100), (0, 0, "START", FLG, 100)]),
        ("PROC_STATUS", "0x84   read only",
         [(31, 4, "reserved (0)", RSV, 624), (3, 3, "ERROR", VAL, 100), (2, 2, "DONE", VAL, 100),
          (1, 1, "BUSY", VAL, 100), (0, 0, "IDLE", VAL, 100)]),
        ("PROC_INST_COUNT", "0x88   read/write",
         [(31, 10, "reserved", RSV, 624), (9, 0, "program length", DSC, 400)]),
        ("PROC_PC", "0x8C   read only",
         [(31, 10, "reserved (0)", RSV, 624), (9, 0, "program counter", DSC, 400)]),
        ("PROC_ERR_CODE", "0x90   read only",
         [(31, 3, "reserved (0)", RSV, 724), (2, 0, "error code", DSC, 300)]),
        ("DMA status", "0x24, 0x28, 0x30   read only", one("status register of read DMA A, write DMA, read DMA B")),
        ("Debug status", "0x2C   read only",
         [(31, 22, "0", RSV, 100), (21, 19, "write DMA\nFSM", DSC, 110), (18, 16, "read DMA\nFSM", DSC, 110),
          (15, 15, "compute\ndone", VAL, 80), (14, 14, "compute\nbusy", VAL, 80), (13, 13, "output\ndone", VAL, 80),
          (12, 12, "input A\ndone", VAL, 80), (11, 8, "write DMA\n0,err,done,busy", FLG, 128),
          (7, 4, "read DMA\n0,err,done,busy", FLG, 128), (3, 0, "stream\nready/valid", FLG, 128)]),
        ("Stream capture", "0x40 - 0x5C   read only", one("low 32 bits of beat i received on input stream A (i = 0 to 7)")),
        ("Instruction memory", "0x800 + 4i   read/write", one("instruction i (i = 0 to 31); writes ignored while busy")),
    ]
    boxes = []
    texts = [(left, 14, total, 28, "Control and status registers: bit fields", 20, True)]
    y = 76
    for name, access, fields in rows:
        assert sum(f[4] for f in fields) == total, name
        texts.append((6, y + 2, left - 12, 22, name, 15, True))
        texts.append((6, y + 25, left - 12, 18, access, 11, False))
        x = left
        for hi, lo, label, colour, w in fields:
            boxes.append((x, y, w, height_row, label, colour, 11 if w < 130 else 13))
            if hi == lo:
                texts.append((x, y - 19, w, 17, str(hi), 11, False))
            else:
                texts.append((x, y - 19, 30, 17, str(hi), 11, False))
                texts.append((x + w - 30, y - 19, 30, 17, str(lo), 11, False))
            x += w
        y += step
    return boxes, texts, [], left + total + 20, y - 10


def to_diagram(ident, title, page):
    boxes, texts, arrows, width, height = page
    out = [f'  <diagram id="{ident}" name={quoteattr(title)}>',
           f'<mxGraphModel grid="1" gridSize="10" page="1" pageWidth="{width}" pageHeight="{height}">'
           '<root><mxCell id="0"/><mxCell id="1" parent="0"/>']
    cells = []

    def vertex(value, style, x, y, w, h):
        cells.append(f'<mxCell id="{ident}-{len(cells)}" value={quoteattr(value.replace(chr(10), "<br>"))} '
                     f'style="{style}" vertex="1" parent="1">'
                     f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/></mxCell>')

    for x, y, w, h, label, (fill, line), size in boxes:
        vertex(label, f"rounded=0;whiteSpace=wrap;html=1;fillColor={fill};strokeColor={line};fontSize={size};",
               x, y, w, h)
    for points, both in arrows:
        (sx, sy), (tx, ty) = points[0], points[-1]
        mid = "".join(f'<mxPoint x="{x}" y="{y}"/>' for x, y in points[1:-1])
        start = "startArrow=block;startFill=1;" if both else "startArrow=none;"
        cells.append(f'<mxCell id="{ident}-{len(cells)}" style="html=1;rounded=0;endArrow=block;endFill=1;{start}" '
                     f'edge="1" parent="1"><mxGeometry relative="1" as="geometry">'
                     f'<mxPoint x="{sx}" y="{sy}" as="sourcePoint"/><mxPoint x="{tx}" y="{ty}" as="targetPoint"/>'
                     f'<Array as="points">{mid}</Array></mxGeometry></mxCell>')
    for x, y, w, h, label, size, bold in texts:
        vertex(label, f"text;html=1;whiteSpace=wrap;align=center;verticalAlign=middle;fontSize={size};"
                      f"fontStyle={1 if bold else 0};", x, y, w, h)
    return "\n".join(out + cells + ["</root></mxGraphModel>", "  </diagram>"])


def to_png(page, path, scale=2):
    boxes, texts, arrows, width, height = page
    image = Image.new("RGB", (width * scale, height * scale), "white")
    draw = ImageDraw.Draw(image)

    def centred(x, y, w, h, label, size):
        if label:
            bold = size >= 15
            draw.multiline_text(((x + w / 2) * scale, (y + h / 2) * scale), label, font=font(size * scale, bold),
                                fill="black", anchor="mm", align="center", spacing=3 * scale)

    for x, y, w, h, label, (fill, line), size in boxes:
        draw.rectangle([x * scale, y * scale, (x + w) * scale, (y + h) * scale], fill=fill, outline=line,
                       width=scale)
        centred(x, y, w, h, label, size)

    def head(tip, tail):
        dx, dy = tip[0] - tail[0], tip[1] - tail[1]
        n = (dx * dx + dy * dy) ** 0.5
        ux, uy = dx / n, dy / n
        corners = [tip, (tip[0] - 9 * ux - 5 * uy, tip[1] - 9 * uy + 5 * ux),
                   (tip[0] - 9 * ux + 5 * uy, tip[1] - 9 * uy - 5 * ux)]
        draw.polygon([(x * scale, y * scale) for x, y in corners], fill="black")

    for points, both in arrows:
        draw.line([(x * scale, y * scale) for x, y in points], fill="black", width=scale)
        head(points[-1], points[-2])
        if both:
            head(points[0], points[1])
    for x, y, w, h, label, size, bold in texts:
        centred(x, y, w, h, label, size)
    image.save(path)


if __name__ == "__main__":
    pages = [("csr-arch", "CSR architecture", page_architecture(), "csr_architecture.png"),
             ("csr-regs", "CSR registers", page_registers(), "csr_registers.png")]
    path = os.path.join(HERE, "isa.drawio")
    with open(path, encoding="utf-8") as f:
        xml = f.read()
    for ident, title, page, png in pages:
        xml = re.sub(rf'\s*<diagram id="{ident}".*?</diagram>', "", xml, flags=re.S)
        xml = xml.replace("</mxfile>", to_diagram(ident, title, page) + "\n</mxfile>")
        to_png(page, os.path.join(HERE, png))
    count = len(re.findall(r"<diagram ", xml))
    xml = re.sub(r'(<mxfile\b[^>]*\bpages=")\d+(")', rf"\g<1>{count}\g<2>", xml)
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(xml)
    print(f"isa.drawio now has {count} pages")
