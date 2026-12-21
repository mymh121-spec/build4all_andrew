"""Level truck bed and two straight transfer lanes. Coordinates local to the dock."""
import mujoco as mj

from folding import Motion, PITCH, cage, folded, scene, slider
from forklifts import box, DARK, STEEL, TIMBER

HEIGHT = .90
LANES = {1: -.60, 2: .60}
DISTANCE = 4.4
TRAVEL = 3.50
COLORS = {"A": (.04, .58, .61), "B": (.87, .39, .08)}


def truck(world, route):
    color = COLORS[route]
    box(world, (0, -2.45, .44), (2.6, 2.43, .44), (.48, .53, .57))
    for x in (-1.2, 0, 1.2):
        box(world, (x, -2.44, .883), (.024, 2.38, .003), color)
    for x in LANES.values():
        for y in (-1.25, -3.35):
            box(world, (x, y, .884), (.58, .02, .003), color)
        for i in range(14):
            box(world, (x, -.14 - i*.285, .89), (.51, .018, .009), STEEL)
    bed = slider(world, "truck", [0, 0, 0])
    box(bed, (0, 1.2, .805), (1.22, 1.2, .094), STEEL, mass=320, solid=True, name="truck_bed")
    box(bed, (0, 1.95, .584), (.78, 1.85, .136), DARK)
    box(bed, (0, 3.22, 1.51), (1.12, .77, .95), color, mass=1300, solid=True, name="cab")
    box(bed, (0, 3.32, 2.), (1.133, .68, .345), DARK)
    box(bed, (0, 3.22, 2.48), (1.14, .79, .048), STEEL)
    box(bed, (0, 2.44, 2.04), (.74, .017, .233), DARK)
    box(bed, (0, 4., 1.08), (.62, .01, .21), DARK)
    for z in (.98, 1.08, 1.18):
        box(bed, (0, 4.02, z), (.62, .01, .012), STEEL)
    box(bed, (0, 0, .553), (1.16, .046, .07), STEEL)
    box(bed, (0, -.05, .554), (.215, .01, .056), (1., .81, .16))
    box(bed, (0, 4.01, .63), (1.14, .06, .117), STEEL)
    for s in (-1, 1):
        box(bed, (s*.86, 4., .99), (.15, .018, .1), (1., .97, .77))
        box(bed, (s*1.13, 3.1, 1.99), (.016, .026, .35), color)
        box(bed, (s*1.14, 2.88, 1.53), (.025, .083, .018), DARK)
        box(bed, (s*1.25, 3.72, 1.84), (.15, .03, .02), STEEL)
        box(bed, (s*1.39, 3.72, 2.), (.063, .075, .18), DARK)
        box(bed, (s*1.2, 1.23, 1.32), (.023, 1.2, .42), color, solid=True, name=f"edge{s}")
        box(bed, (s*.94, 0, .793), (.107, .01, .047), (.84, .08, .02))
        for y in (.58, 1.46, 3.2):
            for w, r, shade in ((1., .39, DARK), (1.09, .20, STEEL)):
                bed.add_geom(type=mj.mjtGeom.mjGEOM_CYLINDER, size=[r, .105, 0],
                              pos=[s*w, y, .392], quat=[.70710678, 0, .70710678, 0],
                              rgba=[*shade, 1], contype=0, conaffinity=0)


def pallet(world, name, x, height, *, loaded=False):
    unit = slider(world, name, [x, 1.2, HEIGHT + height])
    for i, dx in enumerate((-.455, 0, .455)):
        box(unit, (dx, 0, .068), (.041, .54, .068), TIMBER, solid=True, mass=3, name=f"{name}_skid{i}")
    box(unit, (0, 0, .159), (.50, .55, .023), (.85, .62, .32), solid=True, mass=9, name=name+"_wood")
    if loaded:
        box(unit, (0, 0, .568), (.46, .52, .386), (.87, .7, .48), solid=True, name=name+"_parcel")
        for dx in (-.26, .26):
            box(unit, (dx, 0, .57), (.018, .525, .39), DARK)


def transfer(route, *, returns=(0, 0), shipment=(), approach=True, depart=True, viewer=False):
    """Approach from +Y, transfer across the level sill, leave with the same assets."""
    spec = scene()
    world = spec.worldbody
    truck(world, route)
    carts, pallets = returns
    if shipment and (carts or pallets):
        raise ValueError("하차가 끝나면 상차를 시작하세요.")
    initial = {}
    names = []
    if carts:
        for i in range(carts):
            name = f"empty_C{i}"
            names.append(name)
            cage(world, name, [LANES[1], 1.2 + (i - (carts-1)/2)*PITCH, HEIGHT])
            initial.update(folded(name))
    for i in range(pallets):
        name = f"empty_P{i}"
        names.append(name)
        pallet(world, name, LANES[2], i*.183)
    for row in shipment:
        name = row["asset_id"]
        names.append(name)
        x = LANES[row["slot"]]
        if row["kind"] == "cart":
            cage(world, name, [x, 1.2, HEIGHT], loaded=True)
        else:
            pallet(world, name, x, 0., loaded=True)
    aboard = {"truck": 0., **dict.fromkeys(names, 0.)}
    docked = dict.fromkeys(names, -TRAVEL)
    steps = []
    if approach:
        approaching = ["truck"] if shipment else list(aboard)
        initial.update(dict.fromkeys(approaching, DISTANCE))
        steps.append((f"DOCK  {route}   arrive", 2.7, dict.fromkeys(approaching, 0.)))
    if shipment:
        initial.update(docked)
        steps.append((f"OUT-{route}   load  " + "  ".join(names), 3., aboard))
    elif names:
        steps.append((f"IN   unload  {carts} cages / {pallets} pallets", 3., docked))
    if depart:
        leaving = list(aboard) if shipment else ["truck"]
        steps.append((f"DOCK  {route}   depart", 2.7, dict.fromkeys(leaving, DISTANCE)))
    motion = Motion(spec, initial, (0, .55, 1.1), 10.)
    result = motion.run(steps, viewer)
    for name in names:
        target = motion.data.body("truck").xpos[1] if shipment else -TRAVEL
        if abs(motion.data.joint(name).qpos[0] - target) > .001:
            raise ValueError("상하차 위치가 일치하지 않습니다.")
    return {**result, "route": route, "departed": depart, "transferred": names}
