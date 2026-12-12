"""실제 순회 도중의 좌표와 리프트 센서값을 녹화 화면에 표시한다."""
import mujoco
from PIL import Image, ImageDraw, ImageFont

import aisle_patrol
from aisle_layout import AISLE_Y, LENGTH


LABELS = {"face_aisle": "Align with aisle", "drive_to_lift": "Drive to lift station",
          "raise": "Raise torso", "lower": "Lower torso", "drive_to_exit": "Drive to exit",
          "face_crossing": "Turn into cross aisle", "change_aisle": "Enter next aisle",
          "obstacle_brake": "Brake before the obstacle"}
COLORS = ("#58c9ca", "#efad59", "#98c784", "#a4acf5")


def draw_patrol(model, data, send, fps, *, obstacle_demo=False):
    title = ImageFont.load_default(size=36)
    body = ImageFont.load_default(size=26)
    small = ImageFont.load_default(size=21)
    completed = []
    raised = {}
    previous_time = 0.0
    credit = 0.0
    first = True
    result = None
    cam = mujoco.MjvCamera()
    with mujoco.Renderer(model, 548, 906) as renderer:
        def frame(state, row):
            nonlocal previous_time, credit, first, result
            result = row["result"]
            lane, phase = row["lane"], row["phase"]
            lifting = phase in ("raise", "lower")
            rate = 1 if lifting or obstacle_demo else 5
            credit += (row["t_s"] - previous_time) / rate
            previous_time = row["t_s"]
            if row["result"] == "passed":
                if phase == "raise":
                    raised[lane] = row["lift_m"]
                if phase == "drive_to_exit":
                    completed.append(lane)
            stopped = result == "obstacle_stop"
            done = len(completed) == len(AISLE_Y) or stopped
            if not first and not done and credit < 1 / fps:
                return
            credit = max(0.0, credit - 1 / fps)
            center, distance, azimuth, elevation = aisle_patrol.camera_pose(lane, phase)
            if obstacle_demo:
                center = (-3.45, AISLE_Y[0] - 0.15, 1.12)
                distance, azimuth, elevation = 5.10, 180, -27
                if phase == "obstacle_brake":
                    distance, azimuth, elevation = 5.30, 178, -60
            elif phase == "drive_to_exit" and not done:
                center = (row["base_x_m"], row["base_y_m"], 0.43)
                distance, azimuth, elevation = 2.5, (170 if lane % 2 else -10), -18
            cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = center, distance, azimuth, elevation
            renderer.update_scene(state, cam)
            page = Image.new("RGB", (1280, 720), "#17232c")
            page.paste(Image.fromarray(renderer.render()), (24, 82))
            draw = ImageDraw.Draw(page)
            draw.text((24, 18), "Warehouse patrol", font=title, fill="white")
            draw.text((1255, 29), "4 aisles   /   10 m each", anchor="rt", font=body, fill="#d7e2e8")
            draw.text((956, 95), "Route position", font=body, fill="white")
            # 평면도에서도 본 장면과 같은 월드 좌표를 사용한다.
            def point(x, y):
                return (1106 + 24 * x, 219 - 21 * y)
            for i, y in enumerate(AISLE_Y):
                draw.line((point(-LENGTH / 2, y), point(LENGTH / 2, y)), fill=COLORS[i], width=4)
                if i + 1 < len(AISLE_Y):
                    tip = LENGTH / 2 * (-1) ** i
                    draw.line((point(tip, y), point(tip, AISLE_Y[i+1])), fill="#748795", width=2)
            x, y = point(row["base_x_m"], row["base_y_m"])
            draw.ellipse((x-6, y-6, x+6, y+6), fill="white", outline="#17232c", width=2)
            draw.text((956, 323), "Lift at station", font=body, fill="white")
            for i in range(1, 5):
                y = 380 + 46 * (i-1)
                draw.text((956, y), f"Aisle  {i}", font=small, fill=COLORS[i-1])
                value = f"{raised[i]*100:.1f} cm" if i in raised else "–"
                draw.text((1252, y), value, font=small, anchor="rt", fill="white")
            if row["cargo_x_m"] is not None:
                cx, cy = point(row["cargo_x_m"], row["cargo_y_m"])
                draw.rectangle((cx-4, cy-4, cx+4, cy+4), fill="#efad59")
            draw.text((956, 562), "Cargo   " + row["cargo_state"].replace("_", " "), font=small, fill="white")
            if row["front_range_m"] is not None:
                draw.text((956, 595), f"Front range   {row['front_range_m']:.2f} m", font=small, fill="white")
            label = "Obstacle stop" if stopped else "Patrol complete" if done else LABELS[phase]
            draw.text((24, 649), f"Aisle {lane}   /   {label}", font=body, fill="white")
            draw.text((1254, 653), f"{row['lane_progress_m']:.2f} m     Lift {row['lift_m']*100:.1f} cm"
                      f"     {row['t_s']:.1f} s     {rate}x", anchor="rt", font=small, fill="#d7e2e8")
            send(page, 2*fps if first or done else 1)
            first = False

        passed = aisle_patrol.run(model, data, 200, on_log=lambda row: None, on_frame=frame)
        if not passed and not (obstacle_demo and result == "obstacle_stop"):
            raise RuntimeError("four-aisle patrol did not finish")


def draw_pallet(model, data, send, fps, day, order, *, max_load_kg=None):
    from pallet_order import CATALOG, PALLET_X, PICK_Y, run

    labels = {"to_source": "Drive to the pick location", "engage": "Confirm pad contact",
              "lift": "Lift with assisted grip", "to_pallet": "Carry to P-01",
              "lower": "Lower onto the support", "release": "Release and check stability",
              "pallet_check": "Pallet load verified"}
    title = ImageFont.load_default(size=34)
    body = ImageFont.load_default(size=25)
    small = ImageFont.load_default(size=21)
    next_frame = 0.0
    loaded = {sku: 0 for sku in order}
    final = {}
    camera = mujoco.MjvCamera()
    with mujoco.Renderer(model, 570, 932) as renderer:
        def frame(state, phase, unit, index):
            nonlocal next_frame
            done = phase == "pallet_check"
            if not done and state.time < next_frame:
                return
            next_frame = state.time + 4 / fps - .005
            dropping = phase in ("lower", "release", "pallet_check")
            x = PALLET_X if dropping else state.body("base").xpos[0]+.22
            camera.lookat[:] = [x,PICK_Y,.27 if dropping else .41]
            camera.distance = 1.52 if dropping else 2.05
            camera.azimuth, camera.elevation = 115, -31
            if done:
                camera.lookat[:] = [PALLET_X, PICK_Y + .03, .23]
                camera.distance, camera.azimuth, camera.elevation = 1.35, -82, -34
            renderer.update_scene(state, camera)
            page = Image.new("RGB", (1280,720), "#172d32")
            page.paste(Image.fromarray(renderer.render()), (20,64))
            draw = ImageDraw.Draw(page)
            draw.text((20,13), "Dispatch order   /   " + day, font=title, fill="white")
            draw.text((977,90), "Order for P-01", font=body, fill="white")
            for i,(sku,qty) in enumerate(order.items()):
                y = 162+103*i
                color = tuple(round(c*255) for c in CATALOG[sku].color[:3])
                draw.rectangle((977,y+5,991,y+19),fill=color)
                draw.text((1004,y),sku,font=small,fill="white")
                draw.text((1004,y+30),f"{loaded[sku]} / {qty} loaded",font=small,fill="#b5cfc7")
            if done:
                load = final["pallet_load_kg"]
                caption = "Pallet load   " + (f"{load:.3f} kg" if load is not None else "N/A")
            else:
                caption = f"{CATALOG[unit.split('_')[0]].location}  to  P-01     |     Package {index+1} of {sum(order.values())}"
            draw.text((977,445), "Support check", font=body, fill="white")
            draw.multiline_text((977,487), "Grip released\nStable for 0.5 s", font=small, fill="#b5cfc7", spacing=7)
            draw.text((22,649), labels[phase], font=title, fill="white")
            draw.text((1255,657), caption, font=body, fill="#a7e3d6",anchor="rt")
            send(page, 3*fps if done else 1)

        def log(row):
            loaded.update(row["loaded"])
            if row["phase"] == "pallet_check":
                final.update(row)

        if not run(model,data,order,day,200,on_log=log,on_frame=frame,max_load_kg=max_load_kg):
            raise RuntimeError("pallet checks did not pass")
        frame(data,"pallet_check","",sum(order.values()))
