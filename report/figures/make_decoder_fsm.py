"""Writes decoder_fsm.drawio and its PNG preview: states as circles, transitions as curved arrows.
States follow rtl/decoder.sv.

An existing decoder_fsm.drawio is never overwritten, so edits made in draw.io are safe.
"""
import os
from xml.sax.saxutils import quoteattr

from PIL import Image, ImageDraw

from make_isa_figures import font

HERE = os.path.dirname(os.path.abspath(__file__))
WIDTH, HEIGHT, RADIUS = 1230, 800, 58

STATES = {   # name: centre
    "S_IDLE": (120, 130), "S_FETCH": (690, 130), "S_EXEC": (690, 670), "S_DRAIN": (120, 670),
    "S_ISSUE": (430, 400), "S_COMP": (605, 400), "S_WAIT": (780, 400), "S_SYNC": (955, 400),
    "S_FETCHW": (1140, 400),
}

ARROWS = [   # from, to, control point, label, position of the label on the curve (0..1)
    ("S_IDLE", "S_FETCH", (405, 40), "START", 0.5),
    ("S_FETCH", "S_FETCHW", (1090, 160), "read", 0.5),
    ("S_FETCHW", "S_EXEC", (1090, 640), "instruction", 0.5),
    ("S_EXEC", "S_FETCH", (-170, 400), "SET / JUMP", 0.5),
    ("S_EXEC", "S_ISSUE", (470, 570), "load / store", 0.65),
    ("S_EXEC", "S_COMP", (585, 540), "compute", 0.5),
    ("S_EXEC", "S_WAIT", (800, 540), "WAIT", 0.5),
    ("S_EXEC", "S_SYNC", (915, 570), "JUMP + wait", 0.65),
    ("S_ISSUE", "S_FETCH", (470, 230), "accepted", 0.35),
    ("S_COMP", "S_FETCH", (585, 260), "accepted", 0.5),
    ("S_WAIT", "S_FETCH", (800, 260), "ready", 0.5),
    ("S_SYNC", "S_FETCH", (915, 230), "GO", 0.35),
    ("S_EXEC", "S_DRAIN", (405, 770), "last instruction *", 0.5),
    ("S_DRAIN", "S_IDLE", (30, 400), "done", 0.5),
]

NOTE = ("* the last instruction goes to S_DRAIN instead of S_FETCH, also from S_ISSUE, S_COMP and S_WAIT.\n"
        "An error in any state returns to S_IDLE.")


def point(a, c, b, t):
    return tuple((1 - t) ** 2 * a[i] + 2 * (1 - t) * t * c[i] + t ** 2 * b[i] for i in range(2))


def on_circle(centre, towards):
    dx, dy = towards[0] - centre[0], towards[1] - centre[1]
    n = (dx * dx + dy * dy) ** 0.5
    return centre[0] + RADIUS * dx / n, centre[1] + RADIUS * dy / n


def curve(source, target, control):
    return on_circle(STATES[source], control), control, on_circle(STATES[target], control)


def to_drawio():
    cells = []
    for name, (x, y) in STATES.items():
        cells.append(f'<mxCell id="{name}" value="{name}" style="ellipse;whiteSpace=wrap;html=1;fontSize=15;" '
                     f'vertex="1" parent="1"><mxGeometry x="{x - RADIUS}" y="{y - RADIUS}" width="{2 * RADIUS}" '
                     f'height="{2 * RADIUS}" as="geometry"/></mxCell>')
    for i, (source, target, control, _, _) in enumerate(ARROWS):
        cells.append(f'<mxCell id="edge{i}" style="curved=1;html=1;endArrow=classic;" edge="1" parent="1" '
                     f'source="{source}" target="{target}"><mxGeometry relative="1" as="geometry">'
                     f'<Array as="points"><mxPoint x="{control[0]}" y="{control[1]}"/></Array></mxGeometry></mxCell>')
    for i, (source, target, control, label, t) in enumerate(ARROWS):
        x, y = point(*curve(source, target, control), t)
        w = 8 * len(label) + 10
        cells.append(f'<mxCell id="label{i}" value={quoteattr(label)} style="text;html=1;align=center;'
                     f'verticalAlign=middle;fontSize=13;labelBackgroundColor=#ffffff;" vertex="1" parent="1">'
                     f'<mxGeometry x="{round(x - w / 2)}" y="{round(y - 10)}" width="{w}" height="20" '
                     f'as="geometry"/></mxCell>')
    note = quoteattr(NOTE.replace("\n", "<br>"))
    cells.append(f'<mxCell id="note" value={note} style="text;html=1;align=center;verticalAlign=middle;fontSize=13;" '
                 f'vertex="1" parent="1"><mxGeometry x="260" y="755" width="860" height="40" as="geometry"/></mxCell>')
    return ('<mxfile host="app.diagrams.net" pages="1">\n<diagram id="decoder-fsm" name="Decoder FSM">\n'
            f'<mxGraphModel grid="1" gridSize="10" page="1" pageWidth="{WIDTH}" pageHeight="{HEIGHT}">'
            '<root><mxCell id="0"/><mxCell id="1" parent="0"/>\n' + "\n".join(cells) +
            "\n</root></mxGraphModel>\n</diagram>\n</mxfile>\n")


def to_png(path, scale=3):
    image = Image.new("RGB", (WIDTH * scale, HEIGHT * scale), "white")
    draw = ImageDraw.Draw(image)

    def text(x, y, label, size, background=False):
        args = dict(xy=(x * scale, y * scale), text=label, font=font(size * scale), anchor="mm", align="center")
        if background:
            draw.rectangle(draw.multiline_textbbox(**args), fill="white")
        draw.multiline_text(fill="black", spacing=4 * scale, **args)

    for source, target, control, _, _ in ARROWS:
        a, c, b = curve(source, target, control)
        points = [point(a, c, b, i / 100) for i in range(101)]
        draw.line([(x * scale, y * scale) for x, y in points], fill="black", width=2 * scale, joint="curve")
        dx, dy = b[0] - c[0], b[1] - c[1]
        n = (dx * dx + dy * dy) ** 0.5
        ux, uy = dx / n, dy / n
        corners = [b, (b[0] - 15 * ux - 7 * uy, b[1] - 15 * uy + 7 * ux),
                   (b[0] - 15 * ux + 7 * uy, b[1] - 15 * uy - 7 * ux)]
        draw.polygon([(x * scale, y * scale) for x, y in corners], fill="black")
    for name, (x, y) in STATES.items():
        draw.ellipse([(x - RADIUS) * scale, (y - RADIUS) * scale, (x + RADIUS) * scale, (y + RADIUS) * scale],
                     fill="white", outline="black", width=2 * scale)
        text(x, y, name, 17)
    for source, target, control, label, t in ARROWS:
        text(*point(*curve(source, target, control), t), label, 15, True)
    text(690, 775, NOTE, 14)
    image.save(path)


if __name__ == "__main__":
    path = os.path.join(HERE, "decoder_fsm.drawio")
    if os.path.exists(path):
        raise SystemExit("decoder_fsm.drawio exists; delete it first to generate it again")
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(to_drawio())
    to_png(os.path.join(HERE, "decoder_fsm.png"))
    print("written", path)
