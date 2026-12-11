"""Export the board's polygon outline and component drills as Cricut cut paths."""

import re
import subprocess
import sys
import tempfile
from decimal import Decimal
from pathlib import Path
from xml.etree import ElementTree


def outline_points(board):
    graphics = re.findall(r"^\t\(gr_.*?^\t\)", board.read_text(), re.M | re.S)
    outlines = [graphic for graphic in graphics if '(layer "Edge.Cuts")' in graphic]
    if len(outlines) != 1 or not outlines[0].startswith("\t(gr_poly"):
        raise ValueError("Expected a single Edge.Cuts polygon in the KiCad board.")
    coordinates = re.findall(r"\(xy ([-\d.]+) ([-\d.]+)\)", outlines[0])
    return [(Decimal(x), Decimal(y)) for x, y in coordinates]


def component_drills(drill_file):
    diameters = {}
    component_tool = False
    selected_tool = None
    for line in drill_file.read_text().splitlines():
        if line.startswith("; #@! TA.AperFunction"):
            component_tool = line.endswith(",ComponentDrill")
        elif match := re.fullmatch(r"T(\d+)C([\d.]+)", line):
            if component_tool:
                diameters[match[1]] = Decimal(match[2])
            component_tool = False
        elif match := re.fullmatch(r"T(\d+)", line):
            selected_tool = match[1]
        elif match := re.fullmatch(r"X([-\d.]+)Y([-\d.]+)", line):
            if selected_tool in diameters:
                # Excellon Y increases upward. KiCad board and SVG Y increase downward.
                yield Decimal(match[1]), -Decimal(match[2]), diameters[selected_tool]


def export_svg(kicad_cli, board, output):
    points = outline_points(board)
    xs, ys = zip(*points)
    left, top = min(xs), min(ys)
    width, height = max(xs) - left, max(ys) - top
    outline = "M " + " L ".join(f"{x-left} {y-top}" for x, y in points) + " Z"

    with tempfile.TemporaryDirectory() as work:
        subprocess.run(
            [
                kicad_cli, "pcb", "export", "drill", "--format", "excellon",
                "--drill-origin", "absolute", "--excellon-units", "mm",
                "--excellon-zeros-format", "decimal", "--output", work + "/", str(board),
            ],
            check=True,
        )
        drill_file = Path(work) / board.with_suffix(".drl").name
        holes = list(component_drills(drill_file))
    if not holes:
        raise ValueError("No round component drills found in the KiCad drill export.")

    paths = [outline]
    for x, y, diameter in holes:
        cx, cy = x - left, y - top
        radius = diameter / 2
        low, high = cx - radius, cx + radius
        paths.append(
            f"M {low} {cy} A {radius} {radius} 0 0 1 {high} {cy} "
            f"A {radius} {radius} 0 0 1 {low} {cy} Z"
        )

    svg = ElementTree.Element(
        "svg", xmlns="http://www.w3.org/2000/svg", width=f"{width}mm",
        height=f"{height}mm", viewBox=f"0 0 {width} {height}",
    )
    ElementTree.SubElement(
        svg, "path", {"fill": "#000000", "fill-rule": "evenodd", "d": "\n".join(paths)}
    )
    ElementTree.ElementTree(svg).write(output, encoding="utf-8", xml_declaration=True)
    print(f"Created {output} ({width} × {height} mm, {len(holes)} connector holes)")


if __name__ == "__main__":
    cli, pcb, target = sys.argv[1:]
    export_svg(cli, Path(pcb), Path(target))
