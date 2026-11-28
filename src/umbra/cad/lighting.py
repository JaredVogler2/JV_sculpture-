"""LED arm: modular rail, mast sled with vane post, column, carriage, LED head,
snoot with aperture slot, aperture plates and screen feet.

Everything is built in the fixed frame at the nominal LED position
(-L1, 0, led_height).  The LED itself sits on a 20 mm star MCPCB screwed to a
bought aluminium plate; printed parts only touch that plate through four small
pads (thermal estimate in docs/mechanism_notes.md).
"""
from __future__ import annotations

import numpy as np

from ..mechanism import levels
from . import M3, M4, Part, box, cyl, cyl_x, cyl_y, hexagon, prism
from .shutter import led_point, rod_z, shutter_geometry


def arm_geometry(cfg) -> dict:
    """Shared dimensions of the LED arm (fixed frame)."""
    li = cfg.mechanism.lighting
    L = levels(cfg)
    led = led_point(cfg)
    zt = L["table"]
    hw = 0.5 * li.rail_w
    hs = li.heatsink
    x_plate_f = led[0] - 3.1                     # heat-sink front face (die stands 3.1 mm proud)
    g = {"led": led, "table": zt, "hw": hw, "rib": 4.0, "floor": 4.0, "rib_top": zt + 11.0,
         "sled_z0": zt + 4.2, "sled_z1": zt + 19.0, "sled_hw": hw - 4.3,
         "x_join": -215.0, "x_rail_end": led[0] - 75.0, "x_base": -0.5 * cfg.mechanism.base.size[0],
         "sled_x0": led[0] - 54.0, "sled_x1": float(shutter_geometry(cfg)["post"][0]) + 10.0,
         "col_x0": led[0] - 44.0, "col_x1": led[0] - 30.0, "col_hw": 10.0, "col_top": led[2] + 26.0,
         "x_plate_f": x_plate_f, "x_plate_b": x_plate_f - hs[2],
         "hinge_x": led[0] - 18.5, "clamp_y": -8.0, "clamp_x": (led[0] - 40.0, led[0] + 25.0)}
    return g


def _channel(x0, x1, g, floor_z0=None):
    zt = g["table"]
    f0 = zt if floor_z0 is None else floor_z0
    body = box(x0, x1, -g["hw"], g["hw"], f0, zt + g["floor"])
    for s in (-1, 1):
        body = body.union(box(x0, x1, s * (g["hw"] - g["rib"]), s * g["hw"], zt, g["rib_top"]))
    return body


def rail_a(cfg) -> Part:
    """Rail segment bolted under the base floor (LED side)."""
    import cadquery as cq
    g = arm_geometry(cfg)
    sg = shutter_geometry(cfg)
    zt = g["table"]
    L = levels(cfg)
    body = _channel(g["x_join"], g["x_base"], g)
    body = body.union(box(g["x_base"] - 0.01, g["x_base"] + 23.0, -30.0, 30.0, zt, L["floor_bot"] - 0.2))   # tab under the floor
    body = body.union(box(g["x_join"] - 20.0, g["x_join"] + 0.01, -(g["hw"] - g["rib"] - 0.3),
                          g["hw"] - g["rib"] - 0.3, zt, zt + 2.0))                                        # lap tongue
    holes = [(-76.0, -22.0), (-76.0, 22.0), (g["x_join"] - 10.0, -9.0), (g["x_join"] - 10.0, 9.0)]
    for x, y in holes:
        body = body.cut(cyl(0.5 * M3["clear"], zt - 0.01, zt + 4.01, x, y))
        csk = (cq.Workplane("XY").workplane(offset=zt - 0.01).center(x, y).circle(3.3)
               .workplane(offset=1.71).circle(1.7).loft(combine=True))
        body = body.cut(csk)
    # rod rests (low blocks under the rod) and finger guards (arches) in the open channel
    hw, rib, rt = g["hw"], g["rib"], g["rib_top"]
    for x in (-125.0, -185.0):
        body = body.union(box(x - 3, x + 3, -5.0, 5.0, zt + g["floor"] - 0.01, rod_z(cfg, x) - 1.7))
        # finger guard over the push rod: a 45 deg gable (no bridge, no support; a flat bar
        # here was flagged "collapsing overhang" by the slicer)
        prof = [(-hw, rt - 0.01), (-(hw - rib), rt - 0.01), (0.0, rt + (hw - rib)), (hw - rib, rt - 0.01),
                (hw, rt - 0.01), (hw, rt + 3.0), (0.0, rt + 3.0 + hw), (-hw, rt + 3.0)]
        body = body.union(cq.Workplane("YZ").workplane(offset=x + 12.0).polyline(prof).close().extrude(4.0))
    return Part("rail_a", body, [], None, print_orientation="channel floor on the bed",
                supports="none (finger guards are 45 deg gables)", notes="3 perimeters, 20 % infill", infill=0.5)


def rail_b(cfg) -> Part:
    """Outer rail segment carrying the mast sled (distance scale on the +Y rib)."""
    g = arm_geometry(cfg)
    li = cfg.mechanism.lighting
    zt = g["table"]
    x0, x1 = g["x_rail_end"], g["x_join"]
    body = _channel(x0, x1 - 20.0, g).union(_channel(x1 - 20.0, x1, g, zt + 2.0))
    for y in (-9.0, 9.0):                                    # lap joint nuts
        body = body.cut(cyl(0.5 * M3["clear"], zt + 1.99, zt + 4.01, x1 - 10.0, y))
        body = body.cut(hexagon(M3["nut_af"], zt + 2.6, zt + 4.01, x1 - 10.0, y))
    # clamp slot for the sled screws (heads recessed under the floor)
    sx0 = g["clamp_x"][0] - li.distance_adjust - 2.0
    sx1 = g["clamp_x"][1] + li.distance_adjust + 2.0
    body = body.cut(box(sx0, sx1, g["clamp_y"] - 1.7, g["clamp_y"] + 1.7, zt - 0.01, zt + 4.01))
    body = body.cut(box(sx0 - 1.5, sx1 + 1.5, g["clamp_y"] - 3.3, g["clamp_y"] + 3.3, zt - 0.01, zt + 2.0))
    # distance scale: 5 mm ticks, long every 10 mm, on top of the +Y rib
    led_x = g["led"][0]
    for k in range(-4, 5):
        x = led_x + 5.0 * k
        ln = 3.0 if k % 2 == 0 else 1.8
        body = body.cut(box(x - 0.3, x + 0.3, g["hw"] - ln, g["hw"] + 0.01, g["rib_top"] - 0.5, g["rib_top"] + 0.01))
    return Part("rail_b", body, [], None, print_orientation="channel floor on the bed",
                notes="3 perimeters, 20 % infill; joins rail_a with a half lap and 2 x M3", infill=0.5)


def mast_sled(cfg) -> Part:
    """Sled sliding in the rail channel: column socket + integral vane-shaft post."""
    import cadquery as cq
    g = arm_geometry(cfg)
    sg = shutter_geometry(cfg)
    sh = cfg.mechanism.shutter
    px, py = sg["post"]
    z0, z1, hw = g["sled_z0"], g["sled_z1"], g["sled_hw"]
    body = box(g["sled_x0"], g["sled_x1"], -hw, hw, z0, z1)
    # column socket boss
    cx0, cx1, chw = g["col_x0"], g["col_x1"], g["col_hw"]
    body = body.union(box(cx0 - 4, cx1 + 4, -hw, hw, z1, z1 + 14.0))
    body = body.cut(box(cx0 - 0.2, cx1 + 0.2, -chw - 0.2, chw + 0.2, z1 - 0.01, z1 + 14.01))
    for x in (cx0 + 3.5, cx1 - 3.5):
        body = body.cut(cyl_y(0.5 * M3["clear"], -hw - 0.01, -chw + 0.5, x, z1 + 7.0))
    # vane-shaft post (tube) rising to just below the vane hub
    z_post = sg["hub_z0"] - 0.4
    body = body.union(cyl(7.5, z1, z_post, px, py))
    body = body.cut(cyl(4.25, z0 - 0.01, z_post + 0.01, px, py))
    # push-rod tunnel and crank pocket (open to the -Y side for the adjusting nuts)
    body = body.cut(box(g["sled_x0"] - 0.01, g["sled_x1"] + 0.01, -4.6, 3.0, z0 - 0.01, sg["rod_z_mast"] + 2.4))
    body = body.cut(box(px - 12.5, px + 12.5, -hw - 0.01, py + 5.0, z0 - 0.01, z1 - 3.5))
    # clamp screws: M3 x 20 from below through the rail slot into captured nuts
    for x in g["clamp_x"]:
        body = body.cut(cyl(0.5 * M3["clear"], z0 - 0.01, z1 + 0.01, x, g["clamp_y"]))
        body = body.cut(hexagon(M3["nut_af"], z1 - 3.0, z1 + 0.01, x, g["clamp_y"]))
    # pointer notch reading the distance scale on the rail
    body = body.cut(prism([(g["led"][0] - 1.5, hw + 0.01), (g["led"][0] + 1.5, hw + 0.01), (g["led"][0], hw - 2.0)],
                          z1 - 1.0, z1 + 0.01))
    return Part("mast_sled", body, [], None, print_orientation="underside on the bed, post upwards",
                supports="none (5 mm rod tunnel and 25 mm crank-pocket roof are bridges)",
                notes="4 perimeters, 25 % infill", infill=0.55)


def mast_column(cfg) -> Part:
    g = arm_geometry(cfg)
    led = g["led"]
    x0, x1, hw = g["col_x0"], g["col_x1"], g["col_hw"]
    body = box(x0, x1, -hw, hw, g["sled_z1"], g["col_top"])
    for x in (x0 + 3.5, x1 - 3.5):                                                             # socket screws
        body = body.cut(cyl_y(0.5 * M3["tap"], -hw - 0.01, -hw + 8.0, x, g["sled_z1"] + 7.0))
    for k in range(-3, 4):                                                                     # height scale
        z = led[2] + 5.0 * k
        ln = 4.0 if k == 0 else 2.5
        body = body.cut(box(x1 - ln, x1 + 0.01, hw - 0.5, hw + 0.01, z - 0.3, z + 0.3))
    # cable-tie slot for the LED lead (strain relief), below the carriage travel
    body = body.cut(box(x0 - 0.01, x1 + 0.01, -2.0, 2.0, led[2] - 38.0, led[2] - 35.8))
    return Part("mast_column", body, [("ry", 90.0)], None,
                print_orientation="lying on its back face",
                notes="4 perimeters, 30 % infill; 154 mm long; 5 mm height scale", infill=0.6)


def led_carriage(cfg) -> Part:
    """Pinch-clamp carriage on the column: height adjust, carries the pitch hinge lug."""
    g = arm_geometry(cfg)
    led = g["led"]
    x0, x1, hw = g["col_x0"], g["col_x1"], g["col_hw"]
    zc, hx = led[2], g["hinge_x"]
    body = box(x0 - 6, x1 + 6, -hw - 6, hw + 6, zc - 12, zc + 12)
    body = body.cut(box(x0 - 0.25, x1 + 0.25, -hw - 0.25, hw + 0.25, zc - 12.01, zc + 12.01))
    # front hinge lug (full height: prints without overhang)
    body = body.union(box(x1 + 6 - 0.01, hx + 5.0, -7.0, 7.0, zc - 12, zc + 12))
    body = body.cut(cyl_y(0.5 * M3["clear"], -7.01, 7.01, hx, zc))
    # rear pinch clamp: slit + two lugs with an M4 bolt across
    body = body.union(box(x0 - 15, x0 - 6 + 0.01, -8.0, 8.0, zc - 12, zc + 12))
    body = body.cut(box(x0 - 15.01, x0 + 0.01, -1.0, 1.0, zc - 12.01, zc + 12.01))
    body = body.cut(cyl_y(0.5 * M4["clear"], -8.01, 8.01, x0 - 10.5, zc))
    nut = hexagon(M4["nut_af"], 0, 3.0).rotate((0, 0, 0), (1, 0, 0), -90).translate((x0 - 10.5, 5.0, zc))
    body = body.cut(nut)
    # pointer notch reading the column height scale
    body = body.cut(box(x1 + 3.0, x1 + 6.01, hw + 5.0, hw + 6.01, zc - 0.4, zc + 0.4))
    return Part("led_carriage", body, [], None, print_orientation="as modelled, column window vertical",
                supports="none", notes="4 perimeters, 30 % infill; M4 x 25 pinch bolt + nut sets the LED height",
                infill=0.6)


def led_head(cfg) -> Part:
    """Pitch bracket: back plate with two contact ribs for the aluminium plate and two hinge ears."""
    g = arm_geometry(cfg)
    hs = cfg.mechanism.lighting.heatsink
    led = g["led"]
    zc, hx = led[2], g["hinge_x"]
    xb = g["x_plate_b"]                                    # back of the aluminium plate
    x_pad0, x_bp0 = xb - 2.0, xb - 5.0                     # ribs 2 mm proud, back plate 3 mm
    half = 0.5 * hs[0] - 2.0
    body = box(x_bp0, x_pad0, -half, half, zc - half, zc + half)
    for sz in (-1, 1):                                     # two contact ribs (full width: no overhang in print)
        body = body.union(box(x_pad0 - 0.01, xb, -half, half, zc + sz * 20.0 - 3.5, zc + sz * 20.0 + 3.5))
    for sy in (-1, 1):                                     # hinge ears at the outer edges
        y0, y1 = sy * (half - 3.5), sy * half
        body = body.union(box(hx - 5.0, x_bp0 + 0.01, y0, y1, zc - 6, zc + 6))
        body = body.cut(cyl_y(0.5 * M3["clear"], min(y0, y1) - 0.01, max(y0, y1) + 0.01, hx, zc))
    # 45 deg wedge under the upper ear (print orientation: -Y edge on the bed)
    w = x_bp0 - (hx - 5.0)
    body = body.union(prism([(hx - 5.0, half - 3.5), (x_bp0, half - 3.5), (x_bp0, half - 3.5 - w)], zc - 6, zc + 6))
    for sy in (-1, 1):
        for sz in (-1, 1):
            y, z = sy * 20.0, zc + sz * 20.0
            body = body.cut(cyl_x(0.5 * M3["clear"], x_bp0 - 0.01, xb + 0.01, y, z))
            nut = hexagon(M3["nut_af"], 0, 2.2).rotate((0, 0, 0), (0, 1, 0), 90).translate((x_bp0 - 0.01, y, z))
            body = body.cut(nut)
    return Part("led_head", body, [("rx", 90.0)], None, print_orientation="-Y edge on the bed (hinge axis vertical)",
                supports="none (45 deg wedge under the upper ear)",
                notes="PETG recommended above 350 mA; touches the heat sink only along two 7 mm ribs", infill=0.6)


def heatsink_plate(cfg):
    """Bought aluminium plate (hardware envelope)."""
    g = arm_geometry(cfg)
    hs = cfg.mechanism.lighting.heatsink
    led = g["led"]
    return box(g["x_plate_b"], g["x_plate_f"], -0.5 * hs[0], 0.5 * hs[0], led[2] - 0.5 * hs[1], led[2] + 0.5 * hs[1])


def field_opening(cfg) -> dict:
    """Snoot front opening (y, z limits relative to the LED axis) at the snoot face."""
    li = cfg.mechanism.lighting
    d = li.snoot_ahead
    pen = 0.5 * li.emitter_d + 0.8
    h = d * np.tan(np.radians(li.field_h_deg)) + pen
    return {"y0": -h, "y1": h, "z0": -(d * np.tan(np.radians(li.field_down_deg)) + pen),
            "z1": d * np.tan(np.radians(li.field_up_deg)) + pen}


def snoot(cfg) -> Part:
    """Matte-black baffle box: aperture/diffuser slot 5 mm ahead of the die, field stop at the front."""
    g = arm_geometry(cfg)
    sg = shutter_geometry(cfg)
    hs = cfg.mechanism.lighting.heatsink
    led = g["led"]
    zc = led[2]
    xf, xa, xface = g["x_plate_f"], sg["x_aperture"], sg["x_face"]
    half = 0.5 * hs[0]
    body = box(xf, xf + 2.5, -half, half, zc - half, zc + half)                       # flange on the plate
    body = body.union(box(xf, xface, -15.0, 15.0, zc - 15.0, zc + 15.0))
    body = body.cut(box(xf - 0.01, xface - 1.5, -13.0, 13.0, zc - 13.0, zc + 13.0))
    fo = field_opening(cfg)
    body = body.cut(box(xface - 1.51, xface + 0.01, fo["y0"], fo["y1"], zc + fo["z0"], zc + fo["z1"]))
    for sy in (-1, 1):
        for sz in (-1, 1):
            body = body.cut(cyl_x(0.5 * M3["clear"], xf - 0.01, xf + 2.51, sy * 20.0, zc + sz * 20.0))
    # slot for diffuser + aperture plate, loaded from the top; ribs keep the plate square to the axis
    body = body.cut(box(xa - 1.2, xa + 1.2, -12.6, 12.6, zc + 12.99, zc + 15.01))
    for sy in (-1, 1):
        for x0, x1 in ((xa - 2.7, xa - 1.2), (xa + 1.2, xa + 2.7)):
            body = body.union(box(x0, x1, sy * 11.5, sy * 13.01, zc - 13.01, zc + 13.0))
    return Part("snoot", body, [("ry", -90.0)], None, print_orientation="flange on the bed, field stop on top",
                supports="none (26 mm bridge for the field-stop wall)",
                notes="matte black; PETG recommended above 350 mA", infill=0.6)


def aperture_plate(cfg, diameter: float) -> Part:
    """Drop-in aperture plate.  Printed version is for alignment / low current only:
    use 0.3-0.5 mm aluminium or brass sheet (same outline) for continuous operation."""
    sg = shutter_geometry(cfg)
    led = sg["led"]
    zc, xa = led[2], sg["x_aperture"]
    body = box(xa - 0.5, xa + 0.5, -12.4, 12.4, zc - 13.0, zc + 19.0)
    body = body.cut(cyl_x(0.5 * diameter, xa - 0.51, xa + 0.51, 0.0, zc))
    body = body.cut(cyl_x(2.0, xa - 0.51, xa + 0.51, 0.0, zc + 16.0))                # finger hole / hanging hole
    name = f"aperture_plate_{diameter:.1f}".replace(".", "p")
    return Part(name, body, [("ry", -90.0)], None, print_orientation="flat",
                notes="PRINTED PLATE: tests at <= 100 mA only; metal sheet for operation (see docs)", infill=1.0)


def screen_foot(cfg) -> Part:
    """Foot holding a matte card / foam board with its front face on the screen plane."""
    li = cfg.mechanism.lighting
    L = levels(cfg)
    xs, zt = float(cfg.optics.screen_distance), L["table"]
    body = box(xs - 16.0, xs + 26.0, -35.0, 35.0, zt, zt + 22.0)
    body = body.cut(box(xs, xs + li.screen_card_t, -35.01, 35.01, zt + 6.0, zt + 22.01))
    return Part("screen_foot", body, [], None, quantity=2, print_orientation="flat",
                notes="2 perimeters, 10 % infill; optional (a wall works as the screen)", infill=0.3)
