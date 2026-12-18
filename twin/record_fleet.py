"""SQLite 재고 스냅샷으로 두 로봇을 시연한다. 녹화는 재고를 차감하지 않는다."""

import argparse
import json
import tempfile
from collections import Counter
from contextlib import closing
from pathlib import Path

import mujoco
import numpy as np
from fleet import dispatch_timeout, run
from fleet_scene import PALLET, build_fleet
from fleet_cargo import PRODUCTS, payload_kg, split_carts
from imageio_ffmpeg import count_frames_and_secs, write_frames
from l_cart import CART_OFFSETS, DOORS
from pallet_order import load_order_sheet
from PIL import Image, ImageDraw, ImageFont
from sector_stock import (battery_levels, choose_units, connect, dispatch_record, pallet_units,
                          parked_cart_snapshot, snapshot, product_catalog, numbered_carts)


def record(stock, tasks, day, output, *, swap_units=None, order=None, cart_at_dock=False, cart_station=None,
           battery_percent=(100.0, 100.0), destination="A", parked_cart=None, catalog=PRODUCTS,
           cart_no=0, max_load_kg=None):
    model = build_fleet(stock, swap_units=swap_units, cart_at_dock=cart_at_dock, cart_station=cart_station,
                        cart_destination=destination, parked_cart=parked_cart, order=order, catalog=catalog, cart_no=cart_no)
    data = mujoco.MjData(model)
    fps = 24
    cam = mujoco.MjvCamera()
    title = ImageFont.load_default(size=34)
    body = ImageFont.load_default(size=23)
    small = ImageFont.load_default(size=18)
    images = {}
    flagged = []
    cart_event = None
    show_issue = False
    next_frame = 0.0
    count = 0
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp, mujoco.Renderer(model, 550, 908) as renderer:
        pending = Path(tmp) / "fleet.mp4"
        writer = write_frames(
            str(pending), (1280, 720), fps=fps, codec="libx264", output_params=["-movflags", "+faststart"]
        )
        next(writer)

        def seen(robot, rgb, code):
            images[robot] = {"Sector": (Image.fromarray(rgb.copy()), code)}

        def seen_item(robot, rgb, sku):
            images[robot]["Item"] = (Image.fromarray(rgb.copy()), sku)

        def seen_cart(robot, rgb, route):
            images[robot]["Cart QR"] = route

        def logged(event):
            nonlocal show_issue, cart_event
            if event["phase"].startswith("cart_") and "from" in event:
                cart_event = event if event["phase"] not in ("cart_parked", "cart_doors_open", "cart_doors_locked") else None
            if event["phase"] in ("item_mismatch", "item_unreadable"):
                flagged.append(event)
                show_issue = True

        def draw(state, carriers, final=None, view=renderer):
            nonlocal count, next_frame, show_issue
            if not final and not show_issue and state.time < next_frame:
                return
            door_motion = cart_event and cart_event["phase"] in ("cart_open_doors", "cart_close_doors", "cart_lock_doors")
            playback_speed = 1.5 if door_motion else 3 if cart_event and cart_event["phase"] == "cart_transfer" else 10
            next_frame = state.time + playback_speed / fps - 0.005
            offset = CART_OFFSETS[destination]
            cam.lookat[:] = [2.6 + offset / 2, 0, 0.25] if not final else [PALLET[0] + offset, 0.49, 0.22]
            cam.distance, cam.azimuth, cam.elevation = (13.7 + offset, 90, -84) if not final else (1.48, -82, -35)
            if cart_event or final:
                platform = state.body("roll_cage").xpos
                if final or door_motion:
                    cam.lookat[:] = [platform[0], platform[1], 0.83]
                    cam.distance, cam.azimuth, cam.elevation = 3.05, 65, -13
                else:
                    robot_pos = state.body("R1_base").xpos
                    cam.lookat[:] = [(robot_pos[0] + platform[0]) / 2, (robot_pos[1] + platform[1]) / 2, 0.67]
                    cam.distance = 2.75 + 1.3 * np.linalg.norm(robot_pos[:2] - platform[:2])
                    cam.azimuth, cam.elevation = 105, -25
            closeup = next(
                (
                    c
                    for c in carriers
                    if c.unit
                    and (c.level > 1 or c.handling != "box")
                    and c.phase
                    in (
                        "align_level",
                        "scan",
                        "extend_pick",
                        "align_pick",
                        "engage",
                        "raise_item",
                        "clear_shelf",
                        "lower_for_travel",
                    )
                ),
                None,
            )
            if closeup:
                cam.lookat[:] = [
                    closeup.base.xpos[0],
                    closeup.y + closeup.sign * 0.22,
                    closeup.surface * 0.5 + 0.35,
                ]
                cam.distance, cam.azimuth, cam.elevation = 3.6, closeup.sign * 175, -8
                if closeup.handling != "box" and closeup.phase in ("align_pick", "engage", "raise_item"):
                    cam.lookat[:] = state.geom_xpos[closeup.g]
                    cam.distance, cam.azimuth, cam.elevation = .64, closeup.sign * 62, -24
                    next_frame = state.time + 1.5 / fps - .005
            issue = flagged[-1] if show_issue else None
            if issue:
                suffix = "_package_reader" if issue["sku"] == "ROLL_TRAY" else "_item_reader"
                view.update_scene(state, camera=issue["robot"] + suffix)
            else:
                view.update_scene(state, camera=cam)
            page = Image.new("RGB", (1280, 720), "#172d32")
            rgb = view.render()
            if np.max(rgb) == 0:
                raise ValueError("empty MuJoCo video frame")
            page.paste(Image.fromarray(rgb), (18, 72))
            dr = ImageDraw.Draw(page)
            if not final and not closeup and not issue and not cart_event:
                camera = view.scene.camera[0]
                scale = 550 * camera.frustum_near / (camera.frustum_top - camera.frustum_bottom)
                for c in carriers:
                    relative = c.base.xpos - camera.pos
                    depth = relative @ camera.forward
                    px = 18 + 454 + scale * (relative @ np.cross(camera.forward, camera.up)) / depth
                    py = 72 + 275 - scale * (relative @ camera.up) / depth
                    dr.text(
                        (px + 8, py - 12),
                        c.name,
                        font=small,
                        fill="white",
                        stroke_width=2,
                        stroke_fill="#173239",
                    )
            dr.text((19, 16), f"Two-robot dispatch   /   {day}   /   Cart {destination}", font=title, fill="white")
            dr.text((947, 28), "Last camera reads", font=body, fill="#aff0d2")
            for i, robot in enumerate(("R1", "R2")):
                y = 85 + i * 265
                percent = final["batteries"][robot]["percent"] if final else carriers[i].battery.percent
                scanned = images.get(robot, {}).get("Cart QR") or "—"
                dr.text((947, y), f"{robot}   {percent:.0f}%   Cart QR {scanned}", font=body, fill="white")
                for j, name in enumerate(("Sector", "Item")):
                    x = 947 + j * 164
                    dr.text((x, y + 38), name, font=small, fill="#ccd9d2")
                    reading = images.get(robot, {}).get(name)
                    if reading:
                        pic, value = reading
                        page.paste(pic.resize((152, 114), Image.Resampling.LANCZOS), (x, y + 68))
                        dr.text((x, y + 194), value or "Unreadable", font=small, fill="#bce9ce")
                    else:
                        dr.text((x, y + 110), "Awaiting scan", font=small, fill="#ccd9d2")
            if flagged:
                e = flagged[-1]
                dr.text((947, 587), f"Blocked: {e['sector']} / slot {e['slot']}", font=small, fill="#ffd39b")
            if issue:
                peer = next(c for c in carriers if c.name != issue["robot"])
                caption = f"{issue['robot']} flagged slot {issue['slot']} at {issue['sector']}   /   Leaving item on shelf"
                detail = f"Ordered {issue['sku']}   /   Read {issue['scanned_sku'] or 'unreadable'}      |      {peer.name}: {peer.phase.replace('_', ' ')}"
            elif final:
                caption = f"Roll cage at {final['cart']['station']}   /   Doors locked   /   {final['verified_packages']} items"
                if final.get("pallet_load_kg") is not None:
                    caption += f"   /   {final['pallet_load_kg']:.6f} kg"
                    if final.get("max_load_kg") is not None:
                        caption += f" / {final['max_load_kg']:g} kg" + (" OVER" if final.get("load_limit_exceeded") else "")
                detail = f"Robot contacts: {final['robot_contacts']}     Minimum center distance: {final['min_center_distance_m']:.2f} m"
                if flagged or final["outstanding"]:
                    detail = f"Flagged slots: {len(flagged)}     Remaining items: {sum(final['outstanding'].values())}     Robot contacts: {final['robot_contacts']}"
            elif door_motion:
                caption = "Opening the front doors for loading" if cart_event["phase"] == "cart_open_doors" else "Closing and latching both front doors"
                angles = [np.degrees(state.joint("door_" + side).qpos[0]) for side in DOORS]
                detail = f"P-01   /   Parking brake on   /   Left door {angles[0]:.0f} deg   /   Right door {angles[1]:.0f} deg"
            elif cart_event:
                caption = {
                    ("empty_bay", "P-01"): "R1 bringing the empty roll cage to P-01",
                    ("holding", "P-01"): "R1 returning the waiting order to P-01",
                    ("P-01", "holding"): "R1 parking the order for later picking",
                    ("P-01", "outbound"): "R1 taking the loaded roll cage to outbound",
                }[(cart_event["from"], cart_event["to"])]
                detail = f"{cart_event['from']} to {cart_event['to']}   /   {cart_event['phase'][5:].replace('_', ' ')}   /   {cart_event['packages']} items"
            else:
                caption = "       ".join(c.name + "   " + c.phase.replace("_", " ") for c in carriers)
                detail = f"Simulation {state.time:.1f} s   /   10x     |     One robot at a time in the east crossing and pallet zone"
                if closeup:
                    detail = (
                        f"{closeup.name}   /   {closeup.sector}   /   Shelf {closeup.surface:.2f} m"
                        f"    Tool {closeup.face.xpos[2]:.2f} m    Mast travel {closeup.height[0]:.2f} m"
                    )
                    if closeup.handling == "jaws" and closeup.holding():
                        left, right = closeup.jaw_forces
                        detail = f"Bare roll   /   Grip confirmed   /   Left {left:.2f} N   /   Right {right:.2f} N"
            dr.text((20, 632), caption, font=body, fill="white")
            dr.text((20, 680), detail, font=small, fill="#bad1c8")
            repeat = fps * 3 if final else fps * 2 if show_issue else 1
            show_issue = False
            for _ in range(repeat):
                writer.send(np.asarray(page))
            count += repeat

        try:
            report, _ = run(
                model,
                data,
                tasks,
                dispatch_timeout(len(tasks)),
                stock=stock,
                order=order,
                battery_percent=battery_percent,
                destination=destination, catalog=catalog, cart_no=cart_no,
                max_load_kg=max_load_kg,
                on_log=logged,
                on_frame=draw,
                on_scan=seen,
                on_item_scan=seen_item,
                on_cart_scan=seen_cart,
            )
            if report["result"] not in ("passed", "partial", "needs_review"):
                raise ValueError(str(report))
            with mujoco.Renderer(model, 550, 908) as final_view:
                draw(data, [], report, final_view)
        finally:
            writer.close()
        if count_frames_and_secs(str(pending))[0] != count:
            raise ValueError("encoded frame count mismatch")
        pending.replace(output)
    return report


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--stock-db", required=True, type=Path)
    ap.add_argument("--pick-orders", required=True, type=Path)
    ap.add_argument("--ship-date", required=True)
    ap.add_argument("--destination", choices=("A", "B"), help="같은 날 두 목적지가 있으면 촬영할 카트 선택")
    ap.add_argument("--cart-no", type=int, help="분할 주문의 카트 번호(1부터)")
    ap.add_argument("--max-load-kg", type=float, help="카트당 화물 질량 상한(kg)")
    ap.add_argument("--battery-start", type=float, nargs=2, metavar=("R1", "R2"),
                    help="녹화에서만 사용할 로봇별 시작 잔량(0~100%%)")
    ap.add_argument("--swap-units", nargs=2, type=int, metavar=("A", "B"), help="두 상자를 맞바꾼 오배치 시연")
    ap.add_argument("output", type=Path)
    args = ap.parse_args()
    if args.battery_start is not None and not all(0 <= p <= 100 for p in args.battery_start):
        ap.error("배터리 잔량은 0~100% 범위여야 합니다.")
    if args.output.suffix.lower() != ".mp4" or args.output.resolve() == args.stock_db.resolve():
        ap.error("output must be a separate .mp4 file")
    with closing(connect(args.stock_db)) as db:
        catalog = product_catalog(db)
    try:
        orders, max_load_kg = load_order_sheet(args.pick_orders, ship_date=args.ship_date,
                                               by_destination=True, products=catalog, max_load_kg=args.max_load_kg)
    except ValueError as error:
        ap.error(str(error))
    if not args.destination and len(orders) != 1:
        ap.error("같은 날짜에 여러 목적지가 있습니다. --destination A 또는 B를 지정하세요.")
    destination = args.destination or next(iter(orders))[1]
    order = orders.get((args.ship_date, destination))
    if order is None:
        ap.error("해당 날짜와 목적지의 주문이 없습니다.")
    with closing(connect(args.stock_db)) as db:
        db.execute("BEGIN")
        saved = dict(db.execute("SELECT cart_no,manifest FROM dispatches WHERE day=? AND route=?",
                                (args.ship_date, destination)))
        if saved:
            choices = {n: json.loads(s) for n, s in saved.items()}
            total = Counter()
            for part in choices.values():
                total.update(part)
            if total != order:
                ap.error("저장된 주문 수량이 다릅니다.")
        else:
            try:
                parts = split_carts(order, catalog, max_load_kg=max_load_kg)
            except ValueError as error:
                ap.error(str(error))
            choices = numbered_carts(db, destination, parts)
        cart_no = args.cart_no if args.cart_no is not None else next(iter(choices))
        if cart_no not in choices:
            ap.error("해당 카트 번호가 없습니다.")
        order = choices[cart_no]
        previous = dispatch_record(db, args.ship_date, destination, cart_no)
        saved_limit = previous.get("max_load_kg")
        if saved_limit is not None:
            max_load_kg = saved_limit if max_load_kg is None else min(saved_limit, max_load_kg)
        if max_load_kg is not None and payload_kg(order, catalog) > max_load_kg:
            ap.error(f"저장된 카트의 화물이 허용 하중 {max_load_kg:g} kg을 초과합니다.")
        staged = pallet_units(db, args.ship_date, destination, cart_no)
        stock = snapshot(db) + staged
        station = previous.get("cart", {}).get("station")
        levels = args.battery_start if args.battery_start is not None else battery_levels(db)
        parked_cart = parked_cart_snapshot(db, args.ship_date, destination)
    tasks = choose_units(stock, Counter(order) - Counter(u["sku"] for u in staged), allow_short=True)
    if not tasks:
        ap.error("이 날짜에 촬영할 수 있는 미적재 품목이 없습니다.")
    print(
        json.dumps(
            record(
                stock,
                tasks,
                args.ship_date,
                args.output,
                swap_units=args.swap_units,
                order=order,
                cart_station=station,
                battery_percent=levels,
                destination=destination, catalog=catalog, cart_no=cart_no,
                max_load_kg=max_load_kg,
                parked_cart=parked_cart,
            )
        )
    )
