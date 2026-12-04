"""Adds (or replaces) the "Descriptor format" page of isa.drawio and writes desc_format.png.

Every other page of isa.drawio, including edits made in draw.io, is left as it is.
Source of the fields: rtl/desc_table.sv.
"""
import os
import re

from make_csr_figures import to_diagram, to_png
from make_isa_figures import DSC, FLG, VAL

HERE = os.path.dirname(os.path.abspath(__file__))
LEFT, TOTAL, ROW_H, STEP = 200, 1024, 66, 86

ROWS = [   # group name, fields (label, colour, width)
    ("DDR location", [("ddr_base [31:16]  (16 bit)\nSET_DDR_HI", DSC, 342),
                      ("ddr_base [15:0]  (16 bit)\nSET_DDR_LO", DSC, 342),
                      ("stride  (16 bit)\nSET_STRIDE", DSC, 340)]),
    ("Buffer placement", [("lbase: buffer address  (16 bit)\nSET_LBASE", DSC, 462),
                          ("dpool: result buffer  (2 bit)\nSET_LBASE", DSC, 281),
                          ("pool: data is in  (2 bit)\nAGU / DFU", VAL, 281)]),
    ("Shape", [("rows  (11 bit)\nSET_SHAPE", DSC, 342),
               ("cols  (11 bit)\nSET_SHAPE", DSC, 342),
               ("words: footprint  (11 bit)\nfootprint unit / DFU", VAL, 340)]),
    ("Status bits", [(name + "\n(1 bit)", FLG, 146) for name in
                     ("valid", "pending", "ready", "busy", "computing", "res")] + [("sbusy\n(1 bit)", FLG, 148)]),
]


def page():
    boxes = []
    texts = [(LEFT, 14, TOTAL, 28, "Format of one descriptor (16 descriptors)", 20, True)]
    y = 62
    for group, fields in ROWS:
        assert sum(f[2] for f in fields) == TOTAL, group
        texts.append((6, y, LEFT - 12, ROW_H, group, 15, True))
        x = LEFT
        for label, colour, width in fields:
            boxes.append((x, y, width, ROW_H, label, colour, 13))
            x += width
        y += STEP
    texts.append((LEFT, y - 12, TOTAL, 20,
                  "blue: written by SET instructions      green: written by the hardware      orange: status", 12, False))
    return boxes, texts, [], LEFT + TOTAL + 20, y + 16


if __name__ == "__main__":
    path = os.path.join(HERE, "isa.drawio")
    with open(path, encoding="utf-8") as f:
        xml = f.read()
    xml = re.sub(r'\s*<diagram id="desc-format".*?</diagram>', "", xml, flags=re.S)
    xml = xml.replace("</mxfile>", to_diagram("desc-format", "Descriptor format", page()) + "\n</mxfile>")
    count = len(re.findall(r"<diagram ", xml))
    xml = re.sub(r'(<mxfile\b[^>]*\bpages=")\d+(")', rf"\g<1>{count}\g<2>", xml)
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(xml)
    to_png(page(), os.path.join(HERE, "desc_format.png"))
    print(f"isa.drawio now has {count} pages")
