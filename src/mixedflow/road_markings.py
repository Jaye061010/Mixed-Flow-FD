"""View settings and road paint for Figure 3. These polygons do not affect traffic."""

import math
import xml.etree.ElementTree as ET

# Left and right limits of the shot in metres, followed by the centre y coordinate.
CAMERA = {
    "YTDJ": (4., 254., -8.),
    "RML": (0., 220., -12.),
    "XAM-N6": (0., 140., 19.),
    "highD58": (35., 225., -5.3),
}


def midpoints(first, second):
    """A shared lane divider lies halfway between the two lane centre lines."""
    return [((x + u) / 2, (y + v) / 2) for (x, y), (u, v) in zip(first, second)]


def horizontal(left, right, y):
    return [(left, y), (right, y)]


def merge_lines(scene, lanes, left, right):
    # The two ramps have different numbers of lanes. Both main roads have three.
    ytdj = scene == "YTDJ"
    parallel = "we_parallel_" if ytdj else "parallel_"
    bottom = lanes[parallel + "0"]
    top = lanes[parallel + ("4" if ytdj else "3")][0][1]
    for i in (1, 2):
        yield horizontal(left, right, top - (i - .5) * 3.2)

    # Start the next stripe where the ramp straightens out along the main road.
    merge = lanes[":we_merge_0_0" if ytdj else ":merge_pt_0_0"]
    start = next(x for x, y in merge if abs(y - bottom[0][1]) < .01)
    yield horizontal(start, bottom[-1][0], top - 2.5 * 3.2)

    if ytdj:
        # Keep the divider between both ramp lanes through the junction.
        lower = lanes["we_ramp_in_0"] + merge[1:] + [bottom[-1]]
        upper = lanes["we_ramp_in_1"] + lanes[":we_merge_0_1"][1:] + [lanes["we_parallel_1"][-1]]
        yield midpoints(lower, upper)


def weave_lines(lanes, left, right):
    # XAM-N6 has a two-lane service road. Follow it across both internal links.
    points = []
    for edge in ("top_ramp_out_", ":top_diverge_0_", "top_weave_", ":top_merge_3_", "top_ramp_in_"):
        points.extend(midpoints(lanes[edge + "0"], lanes[edge + "1"]))
    yield sorted(set(points))

    start, end = sorted(x for x, _ in lanes["top_weave_0"])
    for i in (1, 2, 3):
        y = (lanes[f"top_weave_{i}"][0][1] + lanes[f"top_weave_{i + 1}"][0][1]) / 2
        # The service road only shares a boundary with the main road in the weave.
        yield horizontal(start, end, y) if i == 1 else horizontal(left, right, y)


def highd_lines(lanes, network, left, right):
    # In a sweep, continue both dividers through the extra 80 m outlet.
    for i in (0, 1):
        lane = f"main_{i}"
        width = float(network.find(f"edge/lane[@id='{lane}']").get("width"))
        y = lanes[lane][0][1] + width / 2
        if "discharge_0" in lanes:
            yield horizontal(0., lanes[f"discharge_{i}"][-1][0], y)
        else:
            yield horizontal(left, right, y)


def dashes(points, span):
    """Place dashes along the entire divider, keeping the spacing through bends."""
    period = span / 43.
    length = period * .59
    half_width = max(.155, span / 764.) / 2
    remainder = 0.
    for (x, y), (u, v) in zip(points, points[1:]):
        distance = math.hypot(u - x, v - y)
        if distance < .001:
            continue
        dx, dy = (u - x) / distance, (v - y) / distance
        start = -remainder
        while start < distance:
            a = max(0, start)
            b = min(distance, start + length)
            if b > a + .01:
                # Walk around a narrow rectangle in the local lane coordinates.
                corners = [(a, -half_width), (a, half_width), (b, half_width),
                           (b, -half_width), (a, -half_width)]
                yield [(x + dx * t - dy * z, y + dy * t + dx * z) for t, z in corners]
            start += period
        remainder = (remainder + distance) % period


def arrow(points, x, span):
    """Find the lane segment at x and rotate the arrow to face the direction of travel."""
    segments = zip(points, points[1:])
    (a, b), (c, d) = next((p, q) for p, q in segments if min(p[0], q[0]) <= x <= max(p[0], q[0]))
    y = b + (x - a) * (d - b) / (c - a)
    distance = math.hypot(c - a, d - b)
    dx, dy = (c - a) / distance, (d - b) / distance
    length = .037 * span
    width = min(.012 * span, 2.23)
    outline = [(-.5, -.16), (.17, -.16), (.17, -.5), (.5, 0),
               (.17, .5), (.17, .16), (-.5, .16), (-.5, -.16)]
    return [(x + dx * u * length - dy * v * width, y + dy * u * length + dx * v * width)
            for u, v in outline]


def shape(points):
    return " ".join(f"{x:.4f},{y:.4f}" for x, y in points)


def lane_paint(scene, net, bounds=None):
    """Write the SUMO overlay to paint.add.xml in the current run directory."""
    network = ET.parse(net)
    lanes = {}
    for lane in network.findall("edge/lane"):
        lanes[lane.get("id")] = [tuple(map(float, pt.split(","))) for pt in lane.get("shape").split()]

    left, right, _ = bounds or CAMERA[scene]
    span = right - left
    if scene in ("YTDJ", "RML"):
        lines = merge_lines(scene, lanes, left, right)
    elif scene == "XAM-N6":
        lines = weave_lines(lanes, left, right)
    else:
        lines = highd_lines(lanes, network, left, right)

    data = ET.Element("additional")
    number = 0
    for points in lines:
        for dash in dashes(points, span):
            ET.SubElement(data, "poly", id=f"divider{number}", type="roadMark", fill="true",
                          layer="10", color="250,252,253", shape=shape(dash))
            number += 1

    # One arrow per incoming lane. The x positions avoid the cars in the paper's shots.
    approaches = {
        "YTDJ": ((":we_merge_2_", 3, 26.), ("we_ramp_in_", 2, 11.25)),
        "RML": (("main_in_", 3, 9.5), (":merge_pt_0_", 1, 21.8)),
        "XAM-N6": (("top_main_in_", 3, 133.6), ("top_ramp_in_", 2, 133.6)),
        "highD58": (("main_", 3, left + .041 * span),),
    }
    for prefix, count, x in approaches[scene]:
        for i in range(count):
            lane = f"{prefix}{i}"
            name = "direction_" + lane.replace(":", "")
            ET.SubElement(data, "poly", id=name, type="directionArrow", fill="true", layer="9",
                          color="255,255,255", shape=shape(arrow(lanes[lane], x, span)))
    ET.ElementTree(data).write("paint.add.xml", encoding="utf8")


def style(scene):
    """Scale the vehicle symbols with the width of the camera view."""
    left, right, _ = CAMERA[scene]
    scale = (right - left) / 160.
    return f"""<viewsettings>
<scheme name="real world">
    <background backgroundColor="255,255,255"/>
    <edges laneEdgeMode="3" laneShowBorders="0" showLinkDecals="0" showLinkRules="0">
        <colorScheme name="by allowed speed (lanewise)" interpolated="0">
            <entry color="87,98,109" threshold="0"/>
            <entry color="87,98,109" threshold="60"/>
        </colorScheme>
    </edges>
    <junctions junctionMode="0" drawShape="1">
        <colorScheme name="uniform"><entry color="87,98,109"/></colorScheme>
    </junctions>
    <vehicles vehicleMode="0" vehicleQuality="2" vehicle_exaggeration="{scale:.6f}" showBlinker="0"/>
    <legend showSizeLegend="0"/>
</scheme></viewsettings>"""
