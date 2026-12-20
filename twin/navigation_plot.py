"""Render the recorded navigation traces as a self-contained GitHub SVG."""

import math
from html import escape


def comparison_svg(rows, walls):
    parts = ['<svg xmlns="http://www.w3.org/2000/svg" width="1080" height="490" viewBox="0 0 1080 490">',
             '<title>Warehouse navigation · MuJoCo</title>',
             '<rect width="1080" height="490" fill="#f6f8f9"/>',
             '<g font-family="Segoe UI,Arial,sans-serif" fill="#162f40">',
             '<defs><clipPath id="map"><rect x="38" y="83" width="360" height="360"/></clipPath></defs>']
    colors = {"pid": "#007977", "pursuit": "#c15b14", "mpc": "#6f4bad"}
    names = {"pid": "PID", "pursuit": "Pure Pursuit", "mpc": "MPC"}

    def label(x, y, text, size=15, bold=400, color="#162f40"):
        parts.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{bold}" '
                     f'fill="{color}">{escape(str(text))}</text>')

    def line(points, color, width=1, dash="none"):
        coords = " ".join(f"{x:.1f},{y:.1f}" for x, y in points)
        parts.append(f'<polyline points="{coords}" fill="none" stroke="{color}" stroke-width="{width}" '
                     f'stroke-linejoin="round" stroke-dasharray="{dash}"/>')

    def xy(p):
        return 218 + 40*p[0], 263 - 40*p[1]

    label(38, 38, "Crossing paths", 24, 650)
    label(38, 65, "1 m grid   /   New obstacle at 1.2 s", 15)
    label(458, 38, "Distance between robot centres", 24, 650)
    label(458, 65, "Metres   /   Sampled every 0.2 s", 15)
    parts.append('<rect x="38" y="83" width="360" height="360" fill="white"/>')
    for i in range(-4, 5):
        line([xy((i, -4.5)), xy((i, 4.5))], "#e0e7eb")
        line([xy((-4.5, i)), xy((4.5, i))], "#e0e7eb")
    parts.append('<g clip-path="url(#map)">')
    for i, wall in enumerate(walls):
        x, y = xy((wall.x, wall.y))
        color = "#da5162" if i == len(walls)-1 else "#415765"
        parts.append(f'<rect x="{x-40*wall.hx}" y="{y-40*wall.hy}" width="{80*wall.hx}" '
                     f'height="{80*wall.hy}" fill="{color}" transform="rotate({-math.degrees(wall.yaw)} {x} {y})"/>')
    if rows[0]["events"][0]["paths"][0]:
        line(map(xy, rows[0]["events"][0]["paths"][0]), "#8595a0", 2, "4 4")
    xmax = max(5, math.ceil(max(r["elapsed_s"] for r in rows)/5)*5)
    traces = [[(s["t_s"], math.dist(*s["xy"])) for s in r["trace"]] for r in rows]
    ymax = max(6, math.ceil(max((d for trace in traces for _, d in trace), default=0)))

    def chart(t, gap):
        return 493 + 540*t/xmax, 303 - 207*gap/ymax

    for row in rows:
        if not row["trace"]:
            continue
        for idx in (0, 1):
            line((xy(s["xy"][idx]) for s in row["trace"]), colors[row["controller"]] if not idx else "#34495e",
                 2.8, "none" if not idx else "7 5")
    parts.append("</g>")
    label(58, 251, "R1", 14, 650)
    label(228, 408, "R2", 14, 650)
    label(38, 470, "Dotted line shows the initial R1 plan", 14)
    for gap in (0, ymax/3, 2*ymax/3, ymax):
        line([chart(0, gap), chart(xmax, gap)], "#cdd9df")
        label(457, chart(0, gap)[1]+4, f"{gap:.1f}", 13)
    for tick in range(6):
        t = xmax*tick/5
        label(chart(t, 0)[0]-4, 325, f"{t:g}s", 13)
    line([chart(0, 1.2), chart(xmax, 1.2)], "#d54d55", 1.5, "5 4")
    label(498, chart(0, 1.2)[1]+17, "1.2 m stop threshold", 13, 600, "#a52c34")
    for row, trace in zip(rows, traces):
        if trace:
            line((chart(t, d) for t, d in trace), colors[row["controller"]], 2.6)
    for i, row in enumerate(rows):
        x = 459 + i*198
        col = colors[row["controller"]]
        line([(x, 361), (x+26, 361)], col, 4)
        label(x+34, 367, names[row["controller"]], 17, 650, col)
        label(x, 398, f'{row["elapsed_s"]:.2f} s', 21, 650)
        label(x, 423, f'Min. distance {row["min_center_distance_m"]:.3f} m', 14)
        label(x, 447, row["result"], 14, 600)
    return "\n".join([*parts, "</g></svg>", ""])
