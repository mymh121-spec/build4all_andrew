"""물류센터 주행, 트레이 이송 또는 구 운반을 720p MP4로 저장한다."""
import argparse
import tempfile
from pathlib import Path

import mujoco
import numpy as np

from mission_view import camera_pose
from aisle_layout import CARGO_LAYOUTS, MAX_RACK_HEIGHT_M
from run_warehouse import run
from build_scene import build
from tray_transfer import place_tray_on_shelf
import sphere_carry


FPS = 24
WIDTH, HEIGHT = 1280, 720
CAPTIONS = {
    "settle": ("A warehouse robotics lab on a laptop", "Follow a simulated box from the worktable to the bread tray."),
    "approach": ("Dock at the worktable", "The robot checks position, heading and speed before raising its lift."),
    "raise": ("Bring the hand up to the box", "The lift moves while the wheels stay parked."),
    "touch": ("Measure fingertip contact", "The index finger must press against the box for half a second."),
    "lift_box": ("Lift with a virtual spring", "A simulated spring now assists the wrist. The box must clear the table for one second."),
    "back_out": ("Make room to turn", "Watch the box travel with the hand as the base reverses."),
    "carry": ("Drive to the shelf", "The controller steers the box toward the center of the open tray."),
    "place": ("Lower the box between the four rims", "The controller checks the footprint of the rotated box before release."),
    "release": ("Release and measure the load", "With the spring off and the hand withdrawn, the tray must support the box for one second."),
    "sphere_align": ("Turn toward the sphere", "A 1 kg sphere rests on the floor. Its diameter is 50 cm."),
    "sphere_approach": ("Open both arms and approach", "The left and right tracks bring the robot within reach."),
    "sphere_grasp": ("Check contact at both hands", "Fingertips on both sides must touch before the virtual grip can engage."),
    "sphere_lift": ("Lift with two assisted contact points", "Two force-limited virtual springs connect the measured contacts on the fingers and sphere."),
    "sphere_turn": ("Turn while holding the sphere", "The left and right tracks run in opposite directions for the loaded turn."),
    "sphere_drive": ("Carry the sphere on tracks", "Distance starts after the turn. The simulator checks fingertip contact and floor clearance every 2 ms."),
    "sphere_stop": ("Stop with the load held", "The base and sphere must settle for one second while both hands stay in contact."),
}


def readout(row):
    phase = row["phase"]
    if phase.startswith("sphere_"):
        if phase == "sphere_turn":
            return f"Turn  {row['loaded_turn_deg']:.1f} / 25 deg"
        if phase in ("sphere_drive", "sphere_stop"):
            return f"Base  {row['base_travel_m']:.2f} m     Sphere  {row['sphere_travel_m']:.2f} m"
        state = "ON" if row["assist_active"] else "OFF"
        return f"Clearance  {100 * row['sphere_clearance_m']:.1f} cm     Spring {state}"
    if phase == "touch":
        return f"Fingertip  {row['index_box_force_n']:.2f} N     Contact  {row['index_box_contact_s']:.2f} s"
    if phase == "lift_box":
        return f"Above table  {100 * row['above_table_m']:.1f} cm     Spring ON"
    if phase == "release":
        load = row["tray_load_kg"]
        return "Tray load  " + (f"{load:.3f} kg" if load is not None else "N/A") + "     Spring OFF"
    if phase in ("back_out", "carry", "place"):
        return f"Tray center  {100 * row['tray_error_m']:.1f} cm away     Spring ON"
    return f"Parking error  {row['park_error_m'] * 100:.1f} cm     Lift  {row['lift_m'] * 100:.1f} cm"


def record(output, *, carry_sphere=False, four_aisles=False, rack_height_m=None, cargo_layout="centered",
           cargo_model=None, pick_orders=None, ship_date=None, max_load_kg=None):
    try:
        from imageio_ffmpeg import count_frames_and_secs, write_frames
        from PIL import Image, ImageDraw, ImageFont
    except ImportError as error:
        raise SystemExit("Recording requires Pillow>=10.1 and imageio-ffmpeg. See README.") from error
    if output.suffix.lower() != ".mp4":
        raise ValueError("output must be an .mp4 path")
    if pick_orders:
        import pallet_order
        orders, max_load_kg = pallet_order.load_order_sheet(pick_orders, ship_date=ship_date,
                                                           demo_stock=True, max_load_kg=max_load_kg)
        order = orders[ship_date]
        model = pallet_order.build_cell(rack_height_m)
    else:
        model, _ = build(four_aisles=four_aisles, rack_height_m=rack_height_m, cargo_layout=cargo_layout, cargo_model=cargo_model)
    data = mujoco.MjData(model)
    if not carry_sphere and not four_aisles and not pick_orders:
        place_tray_on_shelf(model, data)
    object_name = "obj_sphere" if carry_sphere else "obj_box"
    first_phase = "sphere_align" if carry_sphere else "settle"
    final_phase = "sphere_stop" if carry_sphere else "release"
    title_font = ImageFont.load_default(size=37)
    body_font = ImageFont.load_default(size=24)
    label_font = ImageFont.load_default(size=22)
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as folder:
        pending = Path(folder) / "transfer.mp4"
        writer = write_frames(str(pending), (WIDTH, HEIGHT), fps=FPS, codec="libx264",
                              output_params=["-movflags", "+faststart"], macro_block_size=1)
        frame_number = 0
        next(writer)

        def send(canvas, frames):
            nonlocal frame_number
            pixels = np.asarray(canvas)
            for _ in range(frames):
                writer.send(pixels)
            frame_number += frames

        def draw_transfer():
            with mujoco.Renderer(model, HEIGHT - 150, WIDTH) as renderer:
                def picture(state, phase):
                    camera = mujoco.MjvCamera()
                    center, camera.distance, camera.azimuth, camera.elevation = camera_pose(
                        phase, state.body(object_name).xpos)
                    camera.lookat[:] = center
                    renderer.update_scene(state, camera)
                    return Image.fromarray(renderer.render())

                mujoco.mj_forward(model, data)
                intro = Image.new("RGB", (WIDTH, HEIGHT), "#15232c")
                intro.paste(picture(data, first_phase), (0, 0))
                draw = ImageDraw.Draw(intro)
                draw.text((24, 582), "Robot practice for students without lab hardware", font=title_font, fill="white")
                draw.text((25, 633), "Run the warehouse task in Python and inspect each contact in MuJoCo.",
                          font=body_font, fill="#d4e0e4")
                mode = "--carry-sphere" if carry_sphere else "--to-tray"
                draw.text((25, 674), f"python twin/run_warehouse.py {mode} --viewer", font=label_font, fill="#a7e3d6")
                send(intro, 5 * FPS)
                motion_start = frame_number

                def frame(data, row):
                    done = row["phase"] == final_phase and row["result"] == "passed"
                    if not done and row["t_s"] < (frame_number - motion_start) / FPS:
                        return
                    canvas = Image.new("RGB", (WIDTH, HEIGHT), "#15232c")
                    canvas.paste(picture(data, row["phase"]), (0, 44))
                    draw = ImageDraw.Draw(canvas)
                    draw.text((24, 8), "BUILD 4 ALL    /    Warehouse digital twin", font=label_font, fill="white")
                    draw.text((WIDTH - 24, 8), f"MuJoCo   |   {row['t_s']:.2f} s", font=label_font,
                              fill="#b4cdd5", anchor="rt")
                    title, description = CAPTIONS[row["phase"]]
                    if done and carry_sphere:
                        title = "Sphere carry complete"
                        description = (f"Minimum carry clearance {100 * row['min_carry_clearance_m']:.1f} cm. "
                                       f"Stopped and held for {row['held_s']:.1f} s.  |  G1: MuJoCo Menagerie / Unitree")
                    elif done:
                        title = "Transfer complete"
                        description = (f"Box supported for {row['held_s']:.1f} s. Closest rim clearance "
                                       f"{100 * row['rim_margin_m']:.1f} cm.  |  G1 model: MuJoCo Menagerie / Unitree")
                    draw.text((24, HEIGHT - 94), title, font=title_font, fill="white")
                    draw.text((WIDTH - 24, HEIGHT - 84), readout(row), font=label_font,
                              fill="#a7e3d6", anchor="rt")
                    draw.text((25, HEIGHT - 41), description, font=body_font, fill="#d4e0e4")
                    send(canvas, 3 * FPS if done else 1)

                if carry_sphere:
                    passed = sphere_carry.run(model, data, 35, on_frame=frame, on_log=lambda row: None)
                else:
                    passed = run(model, data, 50, to_tray=True, on_frame=frame, on_log=lambda row: None)
                if not passed:
                    raise RuntimeError("transfer did not pass")

                if not carry_sphere:
                    comparison = Image.new("RGB", (WIDTH, HEIGHT), "#15232c")
                    draw = ImageDraw.Draw(comparison)
                    draw.text((28, 35), "Lab exercise   /   Move the box 2 cm farther in", font=title_font, fill="white")
                    draw.text((28, 104), "The same robot tries two ways of reaching it.", font=body_font, fill="#d4e0e4")
                    for adaptive, left in [(False, 28), (True, 653)]:
                        state = mujoco.MjData(model)
                        state.joint(model.body("obj_box").jntadr[0]).qpos[0] += 0.02
                        result = {}

                        def capture(row):
                            if row["phase"] == "touch" and row["result"] in ("passed", "timeout"):
                                result.update(row)
                                comparison.paste(picture(state, "touch").resize((598, 290)), (left, 180))

                        run(model, state, 18, touch_box=True, adaptive=adaptive, on_log=capture)
                        if not result:
                            raise RuntimeError("comparison did not reach fingertip measurement")
                        label = "Arm target from inverse kinematics" if adaptive else "Fixed arm pose"
                        draw.text((left, 492), label, font=body_font, fill="white")
                        draw.text((left, 541), readout(result), font=label_font, fill="#a7e3d6")
                    draw.text((28, 625), "Students can change one input, repeat the run and explain the result.",
                              font=body_font, fill="white")
                    draw.text((28, 675), "python twin/run_warehouse.py --compare", font=label_font, fill="#a7e3d6")
                    send(comparison, 7 * FPS)
        try:
            if pick_orders:
                from aisle_recording import draw_pallet
                draw_pallet(model, data, send, FPS, ship_date, order, max_load_kg=max_load_kg)
            elif four_aisles:
                from aisle_recording import draw_patrol
                draw_patrol(model, data, send, FPS, obstacle_demo=cargo_layout in ("floor", "fall"))
            else:
                draw_transfer()
        finally:
            writer.close()
        if count_frames_and_secs(str(pending))[0] != frame_number:
            raise OSError("encoded frame count does not match the simulation recording")
        pending.replace(output)
    print(f"{frame_number} frames, {frame_number / FPS:.2f} s, {WIDTH}x{HEIGHT}: {output}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--carry-sphere", action="store_true", help="양손으로 구를 들어 궤도 주행하는 시연 녹화")
    modes.add_argument("--four-aisles", action="store_true", help="10 m 통로 네 개의 연속 주행과 승강 녹화")
    modes.add_argument("--pick-orders", type=Path, help="날짜별 출고 주문표 JSON")
    parser.add_argument("--ship-date", help="적재를 녹화할 출고일 (YYYY-MM-DD)")
    parser.add_argument("--max-load-kg", type=float, help="팔레트 화물 질량 상한(kg)")
    parser.add_argument("--rack-height-m", type=float, help=f"4통로 선반 높이(m, 최대 {MAX_RACK_HEIGHT_M:g})")
    parser.add_argument("--cargo-layout", choices=CARGO_LAYOUTS, help="4통로 녹화의 상자 초기 배치")
    parser.add_argument("--cargo-model", type=Path, help="4통로 녹화에 사용할 화물 MJCF (.xml)")
    args = parser.parse_args()
    if args.max_load_kg is not None and not args.pick_orders:
        parser.error("--max-load-kg requires --pick-orders")
    if bool(args.pick_orders) != bool(args.ship_date) or (args.pick_orders and args.cargo_model):
        parser.error("--pick-orders requires --ship-date and a stock item from the catalog")
    if args.cargo_layout and not args.four_aisles:
        parser.error("--cargo-layout requires --four-aisles")
    try:
        record(args.output, carry_sphere=args.carry_sphere, four_aisles=args.four_aisles,
               rack_height_m=args.rack_height_m, cargo_layout=args.cargo_layout or "centered", cargo_model=args.cargo_model,
               pick_orders=args.pick_orders, ship_date=args.ship_date)
    except (ValueError, OSError) as error:
        parser.error(str(error))
