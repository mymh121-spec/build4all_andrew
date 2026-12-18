"""두 궤도 로봇, 온보드 카메라, 4개 라인과 실물 단위 재고를 하나의 MuJoCo 장면으로 조립한다."""

import math
import re
from collections import Counter
import xml.etree.ElementTree as ET

import cv2
import mujoco
import numpy as np
from aisle_layout import AISLE_Y, warehouse_racks
from build_scene import WORLD_XML, _wheels, load_upper_body
from l_cart import CART_OFFSETS, DOCK, ROBOT_PIN_X, STATIONS, add_cart
from fleet_cargo import PRODUCTS as CATALOG, cage_plan, packing_version, item_codes, BUILTIN_MARKERS, cart_label
from pallet_order import add_grip
from roll_handling import add_chocks, add_jaws, add_tray, add_roll
from sector_stock import LEVEL_HEIGHTS, SECTORS

HOMES = ((8.6, -3.5), (8.6, 3.5))
CHARGERS = tuple((x + 1.0, y) for x, y in HOMES)
CROSS = 6.1
GATE = 4.1
PALLET = DOCK
CAM_X = 0.45
TAG_ABOVE_DECK = 0.32
MAST_TRAVEL = 2.10
REACH_TRAVEL = 1.10
MARKERS = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
ITEM_MARKERS = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_50)
ITEM_CODES = BUILTIN_MARKERS


def sector_xy(code):
    sector = SECTORS[code]
    return (-2.0 if sector.bay == 1 else 1.4), AISLE_Y[sector.line - 1]


def slot_xy(code, slot):
    x, y = sector_xy(code)
    sign = SECTORS[code].sign
    return x + sign * 0.24 * (slot - 2), y + sign * 0.45


def tag_x(code):
    return sector_xy(code)[0] - SECTORS[code].sign * 0.57


def tag_image(code):
    img = np.full((320, 256), 255, np.uint8)
    img[16:240, 16:240] = cv2.aruco.generateImageMarker(MARKERS, SECTORS[code].marker, 224)
    width = cv2.getTextSize(code, cv2.FONT_HERSHEY_SIMPLEX, 1.3, 3)[0][0]
    cv2.putText(img, code, ((256 - width) // 2, 277), cv2.FONT_HERSHEY_SIMPLEX, 1.3, 0, 3, cv2.LINE_AA)
    rack = f"RACK {SECTORS[code].rack:02d}"
    width = cv2.getTextSize(rack, cv2.FONT_HERSHEY_SIMPLEX, 0.75, 2)[0][0]
    cv2.putText(img, rack, ((256 - width) // 2, 310), cv2.FONT_HERSHEY_SIMPLEX, 0.75, 0, 2, cv2.LINE_AA)
    return img


class CartQRReader:
    def __init__(self):
        self.detector = cv2.QRCodeDetector()

    def read(self, frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY)
        # Reprocess this exposure if subpixel motion blurs the edges of a module.
        binary = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)[1]
        for view in (gray, binary, cv2.resize(gray, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)):
            try:
                found, codes, corners, _ = self.detector.detectAndDecodeMulti(view)
            except cv2.error:
                return None
            if corners is not None and len(corners) != 1:
                return None
            value = codes[0] if found and len(codes) == 1 else ""
            if not value:
                value, corners, _ = self.detector.detectAndDecode(view)
            if value and corners is not None and cv2.contourArea(corners[0]) >= 0.03 * view.size:
                prefix, _, label = value.partition(":")
                if prefix == "CART" and (label in CART_OFFSETS or re.fullmatch(r"[AB]-[0-9]{2,}", label)):
                    return label
                return None
        return None


class Reader:
    def __init__(self, dictionary=MARKERS, codes=None, min_area=0.035):
        self.min_area = min_area
        self.detector = cv2.aruco.ArucoDetector(dictionary)
        self.codes = {s.marker: k for k, s in SECTORS.items()} if codes is None else codes

    def read(self, rgb):
        corners, ids, _ = self.detector.detectMarkers(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
        if ids is None:
            return None
        h, w = rgb.shape[:2]
        # At the scan stop the face marker fills about 13% of the image.
        # Small markers visible through the opposite racks are outside the reading range.
        nearby = [int(i[0]) for pts, i in zip(corners, ids) if cv2.contourArea(pts) > self.min_area * w * h]
        return self.codes.get(nearby[0]) if len(nearby) == 1 else None


def robot(home, jaws=False, upper=None):
    wheels, act = _wheels()
    base_xml = (
        WORLD_XML.replace("WHEELS", wheels)
        .replace("ACTUATORS", act)
        .replace("FRONT_SITES", "")
        .replace("FRONT_RANGES", "")
        .replace("FURNITURE", "")
        .replace("OBJECTS", "")
    )
    source = ET.fromstring(base_xml)
    root = ET.Element("mujoco")
    root.append(source.find("compiler"))
    root.append(source.find("option"))
    root.append(source.find("default"))
    wb = ET.SubElement(root, "worldbody")
    wb.append(source.find("worldbody/body[@name='base']"))
    for tag in ("tendon", "actuator", "sensor"):
        root.append(source.find(tag))
    base = wb.find("body")
    # Forward-looking camera aligned with the back panel when stopped at the cage.
    ET.SubElement(base, "camera", name="cart_reader", pos="-.04 .45 .78",
                  xyaxes="0 -1 0 -.26 0 1", fovy="44")
    ET.SubElement(base, "site", name="tow_pin", pos=f"{ROBOT_PIN_X} 0 0", size=".012")
    ET.SubElement(
        base,
        "geom",
        type="capsule",
        fromto=f"-.22 0 0 {ROBOT_PIN_X} 0 0",
        size=".014",
        mass="0",
        contype="0",
        conaffinity="0",
        rgba=".82 .60 .22 1",
    )
    ET.SubElement(base, "site", name="mast_foot", pos=".24 .12 .02", size=".014")
    head = ET.SubElement(base, "body", name="pick_carriage", pos=".24 .12 .02")
    ET.SubElement(
        head, "joint", name="mast", type="slide", axis="0 0 1", range=f"0 {MAST_TRAVEL}", damping="17"
    )
    ET.SubElement(head, "geom", type="box", pos="0 0 .05", size=".036 .04 .05", mass=".65", rgba=".9 .62 .17 1")
    boom = ET.SubElement(head, "body", name="pick_boom")
    ET.SubElement(
        boom, "joint", name="reach", type="slide", axis="1 0 0", range=f"0 {REACH_TRAVEL}", damping="9"
    )
    ET.SubElement(
        boom,
        "geom",
        type="capsule",
        fromto="0 0 .05 .045 .33 .028",
        size=".012",
        mass=".24",
        rgba=".55 .64 .66 1",
    )
    ET.SubElement(
        boom,
        "geom",
        name="pick_pad",
        type="cylinder",
        pos=".045 .33 .018",
        size=".026 .008",
        mass=".05",
        rgba=".12 .25 .24 1",
    )
    ET.SubElement(boom, "site", name="tool_face", pos=".045 .33 .01", size=".002")
    ET.SubElement(boom, "camera", name="package_reader", pos=".205 .33 .145",
                  xyaxes=".77 0 -.64 0 1 0", fovy="52")
    if jaws:
        add_jaws(boom, root.find("actuator"))
        exclusions = ET.SubElement(root, "contact")
        for side in ("left", "right"):
            ET.SubElement(exclusions, "exclude", body1="pick_boom", body2="jaw_" + side)
    # A downward camera beside the cup looks into the occupied slot at the 45 mm hover.
    ET.SubElement(
        boom, "camera", name="item_reader", pos=".083 .33 .012", xyaxes=".94 0 -.342 0 1 0", fovy="98"
    )
    ET.SubElement(boom, "site", name="boom_tip", pos="0 0 .05", size=".008")
    ET.SubElement(head, "site", name="mast_head", pos="0 0 .05", size=".01")
    ET.SubElement(head, "camera", name="reader", pos=f"{CAM_X - 0.24} .08 .07", xyaxes="1 0 0 0 0 1", fovy="55")
    column = ET.SubElement(
        root.find("tendon"), "spatial", name="pick_column", width=".027", rgba=".85 .65 .26 1"
    )
    for name in ("mast_foot", "mast_head"):
        ET.SubElement(column, "site", site=name)
    beam = ET.SubElement(root.find("tendon"), "spatial", name="reach_beam", width=".016", rgba=".55 .64 .66 1")
    for name in ("mast_head", "boom_tip"):
        ET.SubElement(beam, "site", site=name)
    ET.SubElement(
        root.find("actuator"),
        "position",
        name="reach",
        joint="reach",
        kp="2200",
        kv="65",
        ctrlrange=f"0 {REACH_TRAVEL}",
        forcerange="-70 70",
    )
    ET.SubElement(
        root.find("actuator"),
        "position",
        name="mast",
        joint="mast",
        kp="4000",
        kv="140",
        ctrlrange=f"0 {MAST_TRAVEL}",
        forcerange="-160 160",
    )
    ET.SubElement(root.find("sensor"), "jointpos", name="mast_height", joint="mast")
    s = mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"))
    s.body("base").pos[:2] = home
    if upper is None:
        s.attach(load_upper_body(), site=s.site("mount"), prefix="g1_")
    else:
        mount = s.body("carriage").add_site(name="module_mount", pos=s.site("mount").pos + upper.xyz,
                                            quat=upper.quat, size=[.002, 0, 0])
        s.attach(upper.spec(), site=mount, prefix="module_")
    return s


def packed_poses(units, catalog=CATALOG):
    if not units:
        return {}
    saved = units[0]
    plan = cage_plan(saved.get("packing_order") or {"PARTS": saved.get("packing_count", 4)},
                     saved.get("packing_version", 0), catalog)
    heights = {u["pallet_slot"]: catalog[u["sku"]].height for u in units}
    result = {}
    for u in units:
        slot = plan[u["pallet_slot"] - 1]
        x, y, yaw = u.get("packed_pose") or (slot.x, slot.y, math.pi / 2 if u.get("packing_version") else 0.0)
        surface = LEVEL_HEIGHTS[0] + (heights[slot.below + 1] if slot.below is not None else 0.0)
        result[u["id"]] = (x, y, surface, yaw)
    return result


def build_fleet(stock, rack_height=2.5, *, swap_units=None, cart_at_dock=False, cart_station=None,
                cart_destination="A", parked_cart=None, order=None, catalog=CATALOG, cart_no=0,
                variable_inertia=False, profiles=None):
    if cart_destination not in CART_OFFSETS:
        raise ValueError("롤테이너 목적지는 A 또는 B여야 합니다.")
    levels = [h for h in LEVEL_HEIGHTS if h + TAG_ABOVE_DECK + 0.131 <= rack_height]
    if not levels:
        raise ValueError("선반 높이가 1단 명패의 상단(0.631 m)보다 낮습니다.")
    for u in stock:
        if u.get("pallet_slot") and (u.get("cart_destination", cart_destination) != cart_destination
                                     or u.get("cart_no", 0) != cart_no):
            raise ValueError("보관 중인 주문은 다른 목적지나 번호의 롤테이너로 복원할 수 없습니다.")
        if u["sector"] and SECTORS[u["sector"]].level > len(levels):
            raise ValueError(f"{u['sector']}: 이 랙 높이에 해당 단을 설치할 수 없습니다.")
    xml = ET.fromstring(
        WORLD_XML.replace("WHEELS", "")
        .replace("ACTUATORS", "")
        .replace("FRONT_SITES", "")
        .replace("FRONT_RANGES", "")
        .replace("OBJECTS", "")
        .replace("FURNITURE", warehouse_racks(rack_height, "empty", pick_levels=levels))
    )
    world = xml.find("worldbody")
    world.remove(world.find("body[@name='base']"))
    world.find("geom[@name='floor']").set("size", "20 10 .1")
    for i, (x, y) in enumerate(CHARGERS, 1):
        ET.SubElement(world, "geom", name=f"R{i}_charger_pad", type="box",
                      pos=f"{x} {y} .002", size=".45 .33 .002", rgba=".10 .60 .49 1",
                      contype="0", conaffinity="0")
        ET.SubElement(world, "geom", name=f"R{i}_charger_light", type="box",
                      pos=f"{x} {y + np.sign(y) * .45} .22", size=".12 .04 .22",
                      rgba=".25 .92 .60 1", contype="0", conaffinity="0")
    for tag in ("tendon", "actuator", "sensor"):
        xml.remove(xml.find(tag))
    asset = xml.find("asset")
    # 인쇄면의 UV를 명시해 카메라와 사람이 같은 마커와 주소를 본다.
    ET.SubElement(
        asset,
        "mesh",
        name="sign_face",
        vertex="-.105 0 -.131 .105 0 -.131 .105 0 .131 -.105 0 .131 0 .002 0",
        texcoord="0 0 1 0 1 1 0 1 .5 .5",
        face="0 1 2 0 2 3 1 0 4 2 1 4 3 2 4 0 3 4",
    )
    assets = {}
    ET.SubElement(asset, "mesh", name="cart_qr_face",
                  vertex="-.27 0 -.27 .27 0 -.27 .27 0 .27 -.27 0 .27 0 .002 0",
                  texcoord="0 0 1 0 1 1 0 1 .5 .5", face="0 1 2 0 2 3 1 0 4 2 1 4 3 2 4 0 3 4")
    for route in CART_OFFSETS:
        number = cart_no if route == cart_destination else (parked_cart or {}).get("cart_no", 0)
        qr = cv2.QRCodeEncoder_create().encode("CART:" + cart_label(route, number))
        qr = cv2.copyMakeBorder(qr, 3, 3, 3, 3, cv2.BORDER_CONSTANT, value=255)
        pixels = cv2.resize(qr, None, fx=10, fy=10, interpolation=cv2.INTER_NEAREST)
        fn = f"cart_{route}.png"
        ok, png = cv2.imencode(".png", pixels)
        if not ok:
            raise ValueError("cart QR encoding failed")
        assets[fn] = png.tobytes()
        ET.SubElement(asset, "texture", name="tex_cart_" + route, type="2d", file=fn, vflip="true")
        ET.SubElement(asset, "material", name="qr_" + route, texture="tex_cart_" + route, emission=".5", specular="0")
    # Printed face follows the free carton and contributes no mass or contacts.
    ET.SubElement(
        asset,
        "mesh",
        name="item_label",
        vertex="-.034 -.034 0 .034 -.034 0 .034 .034 0 -.034 .034 0 0 0 -.0005",
        texcoord="0 0 1 0 1 1 0 1 .5 .5",
        face="0 1 2 0 2 3 1 0 4 2 1 4 3 2 4 0 3 4",
    )
    for marker, sku in item_codes(catalog).items():
        label = np.full((256, 256), 255, np.uint8)
        label[14:210, 30:226] = cv2.aruco.generateImageMarker(ITEM_MARKERS, marker, 196)
        width = cv2.getTextSize(sku, cv2.FONT_HERSHEY_SIMPLEX, 0.95, 2)[0][0]
        cv2.putText(label, sku, ((256 - width) // 2, 245), cv2.FONT_HERSHEY_SIMPLEX, 0.95, 0, 2, cv2.LINE_AA)
        fn = f"item_{sku}.png"
        ok, png = cv2.imencode(".png", label)
        if not ok:
            raise ValueError("item label encoding failed")
        assets[fn] = png.tobytes()
        ET.SubElement(asset, "texture", name="tex_" + sku, type="2d", file=fn, vflip="true")
        ET.SubElement(asset, "material", name="label_" + sku, texture="tex_" + sku, emission=".4", specular="0")
    for code, sector in SECTORS.items():
        if sector.level > len(levels):
            continue
        surface = levels[sector.level - 1]
        x, y = sector_xy(code)
        fn = code + ".png"
        ok, png = cv2.imencode(".png", tag_image(code))
        if not ok:
            raise ValueError("tag image encoding failed")
        assets[fn] = png.tobytes()
        ET.SubElement(asset, "texture", name="tex" + code, type="2d", file=fn, vflip="true")
        ET.SubElement(asset, "material", name="ink" + code, texture="tex" + code, emission=".4", specular="0")
        ET.SubElement(
            world,
            "geom",
            name="sign" + code,
            type="mesh",
            mesh="sign_face",
            material="ink" + code,
            pos=f"{tag_x(code)} {y + sector.sign * 0.61} {surface + TAG_ABOVE_DECK}",
            quat="1 0 0 0" if sector.side == "R" else "0 0 0 1",
            contype="0",
            conaffinity="0",
        )
        ET.SubElement(
            world,
            "geom",
            type="box",
            pos=f"{tag_x(code)} {y + sector.sign * 0.625} {surface + TAG_ABOVE_DECK / 2}",
            size=f".012 .008 {TAG_ABOVE_DECK / 2}",
            rgba=".24 .30 .28 1",
        )
        ET.SubElement(
            world,
            "geom",
            name="deck" + code,
            type="box",
            pos=f"{x} {y + sector.sign * 0.515} {surface - 0.02}",
            size=".37 .165 .02",
            rgba=".30 .42 .43 1",
        )
    s = mujoco.MjSpec.from_string(ET.tostring(xml, encoding="unicode"), assets=assets)
    # The camera reads a carton from 4.5 cm away in a warehouse-scale scene.
    s.visual.map.znear = 0.0005
    for i, home in enumerate(HOMES):
        profile = (profiles or {}).get(f"R{i + 1}")
        child = robot(home, jaws=any(u["sku"] == "BARE_ROLL" for u in stock),
                      upper=profile.upper if profile else None)
        if i:
            child.geom("chassis").rgba = [0.80, 0.50, 0.12, 1]
        s.attach(child, frame=s.worldbody.add_frame(), prefix=f"R{i + 1}_")
    if cart_station is None:
        cart_station = "P-01" if cart_at_dock or any(u.get("pallet_slot") for u in stock) else "empty_bay"
    for route in CART_OFFSETS:
        active = route == cart_destination
        station = cart_station if active else (parked_cart or {}).get("station", "empty_bay")
        add_cart(s, station, route, parked=not active)
        manifest = order if active else None
        units = stock if active else (parked_cart or {}).get("units", [])
        saved = next((u for u in units if u.get("packing_order")), {})
        manifest = manifest or saved.get("packing_order")
        if not manifest and active:
            manifest = Counter(u["sku"] for u in stock)
        if manifest and manifest.get("BARE_ROLL"):
            cart_body = s.body("roll_cage" if active else "parked_roll_cage")
            s.geom("pallet_deck" if active else "parked_pallet_deck").condim = 6
            for i, slot in enumerate(cage_plan(manifest, saved.get('packing_version', packing_version(manifest)), catalog)):
                if slot.sku == "BARE_ROLL":
                    prefix = "cart_cradle_" if active else "parked_cradle_"
                    add_chocks(cart_body, slot.x, slot.y, LEVEL_HEIGHTS[0], along_y=True, prefix=f"{prefix}{i}_")
    box = mujoco.mjtGeom.mjGEOM_BOX
    locations = {u["id"]: (u["sector"], u["slot"]) for u in stock if u["sector"]}
    poses = packed_poses([u for u in stock if u.get("pallet_slot")], catalog)
    parked_units = (parked_cart or {}).get("units", [])
    parked_poses = packed_poses(parked_units, catalog)
    if swap_units is not None:
        a, b = swap_units
        if a == b or a not in locations or b not in locations:
            raise ValueError("--swap-units에는 재고에 있는 서로 다른 상자 번호 두 개가 필요합니다.")
        locations[a], locations[b] = locations[b], locations[a]
    for u in [*stock, *parked_units]:
        item = catalog[u["sku"]]
        parked = u["id"] in parked_poses
        parent = s.body("parked_roll_cage") if parked else s.worldbody
        name = ("parked_unit" if parked else "unit") + str(u["id"])
        yaw = 0.0
        if parked:
            x, y, surface, yaw = parked_poses[u["id"]]
            xy = (x, y)
        elif u.get("pallet_slot"):
            x, y, surface, yaw = poses[u["id"]]
            xy = (STATIONS[cart_station] + CART_OFFSETS[cart_destination] + x, DOCK[1] + y)
        else:
            code, slot = locations[u["id"]]
            xy = slot_xy(code, slot)
            surface = levels[SECTORS[code].level - 1]
        half = .006 if item.handling == "tray" else item.height / 2
        body = parent.add_body(name=name, pos=[*xy, surface + half],
                               quat=u.get("cylinder_quat") or [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
        if not parked:
            body.add_freejoint()
            if variable_inertia:
                body.simple = 0  # 무게중심 변경 시 같은 좌표계로 간주하는 최적화 해제
        if item.handling == "jaws":
            add_roll(body, name, item, radius=half, length=item.length, mass=item.mass)
            if not parked and not u.get("pallet_slot"):
                add_chocks(s.worldbody, *xy, surface, along_y=False)
        else:
            body.add_geom(name=name, type=box, size=[item.length / 2, item.width / 2, half],
                          mass=item.mass if item.handling == "box" else item.mass - .11, rgba=item.color)
        if item.handling == "tray":
            label_body = add_tray(parent, body, name, xy, surface, yaw, parked, u.get("roll_pose"))
            label_z = .024
        else:
            label_body, label_z = body, half
        label_body.add_geom(
            name=name + "_label",
            type=mujoco.mjtGeom.mjGEOM_MESH,
            meshname="item_label",
            material="label_" + u["sku"],
            pos=[0, 0, label_z + 0.00015],
            mass=0,
            contype=0,
            conaffinity=0,
        )
        body.add_site(name=name + "_top", pos=[0, 0, item.height - half], size=[0.002, 0, 0])
        if parked or item.handling == "jaws":
            continue
        for i in (1, 2):
            add_grip(s, name, f"R{i}_tool_face", f"R{i}_{name}_grip")
    return s.compile()
