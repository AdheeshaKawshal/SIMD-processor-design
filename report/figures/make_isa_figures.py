"""Builds isa.drawio (editable, 2 pages), PNG previews of both pages and dummy.png.

Run from anywhere:  python make_isa_figures.py
Needs Pillow for the PNG files. Edit the tables below to change the diagrams.
"""
import os
from xml.sax.saxutils import quoteattr

from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))

# fill, border (draw.io's default palette)
OPC = ("#f8cecc", "#b85450")   # opcode
DSC = ("#dae8fc", "#6c8ebf")   # descriptor id
FLG = ("#ffe6cc", "#d79b00")   # flag / mode
VAL = ("#d5e8d4", "#82b366")   # value / shape / address
RSV = ("#f5f5f5", "#999999")   # reserved
HDR = ("#e1d5e7", "#9673a6")   # headings

BIT, LEFT, ROW_H, STEP, TOP = 32, 250, 44, 86, 70


def page_formats():
    """One row of rectangles per instruction format; a field is (high bit, low bit, text, colour)."""
    rows = [
        ("Compute", "VADD VSUB MADD MSUB\nMMUL VMUL VDOT MTRANS",
         [(31, 27, "opcode", OPC), (26, 22, "dst", DSC), (21, 17, "srcA", DSC), (16, 12, "srcB", DSC),
          (11, 11, "S", FLG), (10, 0, "reserved (0)", RSV)]),
        ("Descriptor value", "SET_DDR_HI SET_DDR_LO\nSET_STRIDE",
         [(31, 27, "opcode", OPC), (26, 22, "desc", DSC), (21, 16, "reserved", RSV), (15, 0, "value [15:0]", VAL)]),
        ("Buffer address", "SET_LBASE",
         [(31, 27, "10010", OPC), (26, 22, "desc", DSC), (21, 18, "rsvd", RSV), (17, 16, "pool", FLG),
          (15, 0, "lbase (buffer word address)", VAL)]),
        ("Shape", "SET_SHAPE",
         [(31, 27, "10100", OPC), (26, 22, "desc", DSC), (21, 11, "rows", VAL), (10, 0, "cols (elements)", VAL)]),
        ("Single load", "VLOAD",
         [(31, 27, "11000", OPC), (26, 22, "desc", DSC), (21, 20, "pool", FLG), (19, 0, "reserved", RSV)]),
        ("Paired load", "VLOAD_PAIR",
         [(31, 27, "11001", OPC), (26, 22, "descA", DSC), (21, 17, "descB", DSC), (16, 0, "reserved", RSV)]),
        ("Store", "VSTORE",
         [(31, 27, "11010", OPC), (26, 22, "desc", DSC), (21, 0, "reserved", RSV)]),
        ("Wait", "WAIT",
         [(31, 27, "11101", OPC), (26, 22, "desc", DSC), (21, 21, "M", FLG), (20, 0, "reserved", RSV)]),
        ("Jump", "JUMP",
         [(31, 27, "11110", OPC), (26, 26, "W", FLG), (25, 10, "reserved", RSV), (9, 0, "target", VAL)]),
    ]
    boxes, texts = [], [(LEFT, 14, 32 * BIT, 28, "SIMD processor: 32-bit instruction formats", 20, True)]
    y = TOP
    for name, mnemonics, fields in rows:
        assert sum(h - l + 1 for h, l, _, _ in fields) == 32, name
        texts.append((10, y - 6, LEFT - 20, 22, name, 15, True))
        texts.append((10, y + 16, LEFT - 20, 36, mnemonics, 11, False))
        for hi, lo, label, col in fields:
            x, w = LEFT + (31 - hi) * BIT, (hi - lo + 1) * BIT
            boxes.append((x, y, w, ROW_H, label, col, 13))
            if hi == lo:
                texts.append((x, y - 19, w, 17, str(hi), 11, False))
            else:
                texts.append((x, y - 19, BIT, 17, str(hi), 11, False))
                texts.append((x + w - BIT, y - 19, BIT, 17, str(lo), 11, False))
        y += STEP
    texts.append((LEFT, y - 14, 32 * BIT, 20,
                  "S = srcA is a scalar (VMUL.S)     MTRANS ignores srcB     M = wait mode (ready / idle)     W = wait for the PS (GO) before jumping",
                  12, False))
    return boxes, texts, LEFT + 32 * BIT + 20, y + 20


def page_opcodes():
    groups = [
        ("Compute", [("00000", "VADD", "vector add"), ("00001", "VSUB", "vector subtract"),
                     ("00010", "MADD", "matrix add"), ("00011", "MSUB", "matrix subtract"),
                     ("00100", "MMUL", "matrix multiply"), ("00101", "VMUL / VMUL.S", "element-wise / scalar product"),
                     ("00110", "VDOT", "dot product"),
                     ("00111", "MTRANS", "matrix transpose")]),
        ("Descriptor setup", [("10000", "SET_DDR_HI", "DDR address [31:16]"), ("10001", "SET_DDR_LO", "DDR address [15:0]"),
                              ("10010", "SET_LBASE", "buffer address, result pool"), ("10011", "SET_STRIDE", "DDR row pitch"),
                              ("10100", "SET_SHAPE", "rows and columns")]),
        ("Load / store", [("11000", "VLOAD", "DDR to buffer A or B"), ("11001", "VLOAD_PAIR", "DDR to buffers A and B"),
                          ("11010", "VSTORE", "result to DDR"), ("11101", "WAIT", "wait for a descriptor")]),
        ("Control", [("11110", "JUMP", "jump, optional PS handshake")]),
    ]
    boxes = []
    texts = [(30, 14, 760, 28, "SIMD processor: opcode map  (instruction bits [31:27])", 20, True)]
    y = 60
    for name, ops in groups:
        boxes.append((30, y, 760, 32, name, HDR, 15))
        y += 32
        for code, mnemonic, meaning in ops:
            boxes.append((30, y, 120, 32, code, OPC, 13))
            boxes.append((150, y, 220, 32, mnemonic, DSC, 13))
            boxes.append((370, y, 420, 32, meaning, RSV, 13))
            y += 32
        y += 14
    return boxes, texts, 820, y + 10


def to_drawio(pages):
    out = ['<mxfile host="app.diagrams.net">']
    for number, (title, (boxes, texts, width, height)) in enumerate(pages):
        out.append(f'<diagram id="page{number}" name={quoteattr(title)}>')
        out.append(f'<mxGraphModel grid="1" gridSize="10" page="1" pageWidth="{width}" pageHeight="{height}">'
                   '<root><mxCell id="0"/><mxCell id="1" parent="0"/>')
        cell = 2

        def add(value, style, x, y, w, h):
            nonlocal cell
            value = value.replace("\n", "<br>")
            out.append(f'<mxCell id="c{cell}" value={quoteattr(value)} style="{style}" vertex="1" parent="1">'
                       f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/></mxCell>')
            cell += 1

        for x, y, w, h, label, (fill, line), size in boxes:
            add(label, f"rounded=0;whiteSpace=wrap;html=1;fillColor={fill};strokeColor={line};fontSize={size};",
                x, y, w, h)
        for x, y, w, h, label, size, bold in texts:
            add(label, f"text;html=1;whiteSpace=wrap;align=center;verticalAlign=middle;fontSize={size};"
                       f"fontStyle={1 if bold else 0};", x, y, w, h)
        out.append("</root></mxGraphModel></diagram>")
    out.append("</mxfile>")
    return "\n".join(out)


def font(size, bold=False):
    for name in (("arialbd.ttf" if bold else "arial.ttf"), "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default()


def to_png(page, path, scale=2):
    boxes, texts, width, height = page
    image = Image.new("RGB", (width * scale, height * scale), "white")
    draw = ImageDraw.Draw(image)

    def centred(x, y, w, h, label, size, bold):
        draw.multiline_text(((x + w / 2) * scale, (y + h / 2) * scale), label, font=font(size * scale, bold),
                            fill="black", anchor="mm", align="center", spacing=3 * scale)

    for x, y, w, h, label, (fill, line), size in boxes:
        draw.rectangle([x * scale, y * scale, (x + w) * scale, (y + h) * scale], fill=fill, outline=line,
                       width=scale)
        centred(x, y, w, h, label, size, False)
    for x, y, w, h, label, size, bold in texts:
        centred(x, y, w, h, label, size, bold)
    image.save(path)


def dummy_png(path):
    image = Image.new("RGB", (1200, 560), (232, 232, 232))
    ImageDraw.Draw(image).text((600, 280), "image placeholder", font=font(52), fill=(120, 120, 120), anchor="mm")
    image.save(path)


if __name__ == "__main__":
    formats, opcodes = page_formats(), page_opcodes()
    drawio = os.path.join(HERE, "isa.drawio")
    if os.path.exists(drawio):          # never overwrite edits made in draw.io: delete the file to rebuild it
        raise SystemExit("isa.drawio already exists, nothing written")
    with open(drawio, "w", encoding="utf-8") as f:
        f.write(to_drawio([("Instruction formats", formats), ("Opcode map", opcodes)]))
    to_png(formats, os.path.join(HERE, "isa_formats.png"))
    to_png(opcodes, os.path.join(HERE, "isa_opcodes.png"))
    dummy_png(os.path.join(HERE, "dummy.png"))
    print("written: isa.drawio, isa_formats.png, isa_opcodes.png, dummy.png")
