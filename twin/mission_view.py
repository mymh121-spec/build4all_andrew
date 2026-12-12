"""물리 시각과 실제 판정값을 MuJoCo 뷰어 위에 표시한다."""
import math
import time

import mujoco


PHASE_NAMES = {
    "settle": "Settling", "approach": "Docking", "raise": "Raising lift",
    "touch": "Touching box", "retract": "Retracting arm", "lower": "Lowering lift",
    "lift_box": "Spring-assisted lift", "back_out": "Clearing worktable",
    "carry": "Driving to shelf", "place": "Lowering into bread tray", "release": "Verifying tray support",
    "sphere_align": "Turning toward sphere", "sphere_approach": "Opening arms and approaching",
    "sphere_grasp": "Checking both fingertips", "sphere_lift": "Lifting sphere",
    "sphere_turn": "Turning with sphere held", "sphere_drive": "Carrying on tracks", "sphere_stop": "Stopping with sphere held",
}


def camera_pose(phase, box_pos):
    if phase in ("sphere_align", "sphere_approach"):
        return (0.12, 0.60, 0.40), 3.30, -42, -23
    if phase in ("sphere_grasp", "sphere_lift"):
        return (box_pos[0] - 0.18, box_pos[1] - 0.16, 0.37), 1.75, -36, -10
    if phase in ("sphere_turn", "sphere_drive", "sphere_stop"):
        return (0.43, 1.37, 0.46), 3.05, -32, -16
    if phase in ("place", "release"):
        return (box_pos[0], box_pos[1], 0.47), 0.9, 68, -32
    if phase == "lift_box":
        return (box_pos[0] - 0.03, box_pos[1], 0.60), 0.85, 93, -12
    if phase in ("touch", "retract"):
        return (box_pos[0] - 0.10, box_pos[1], box_pos[2]), 0.74, 115, -24
    return (0.16, -0.17, 0.45), 2.8, 48, -26


class MissionView:
    def __init__(self, window, data, mode, offset_cm, hold_seconds):
        self.window = window
        self.data = data
        self.title = mode if offset_cm is None else f"{mode}   |   Box +{offset_cm:g} cm"
        self.hold_seconds = hold_seconds
        self.camera_distance = None
        self.last_update = -1
        self.touch_pass = None

    def show(self, row):
        result = row.get("result", "running")
        phase = row["phase"]
        target = "obj_sphere" if phase.startswith("sphere_") else "obj_box"
        center, distance, azimuth, elevation = camera_pose(phase, self.data.body(target).xpos)
        if self.camera_distance != distance:
            with self.window.lock():
                self.window.cam.lookat[:] = center
                self.window.cam.distance = distance
                self.window.cam.azimuth = azimuth
                self.window.cam.elevation = elevation
            self.camera_distance = distance
        t = row.get("t_s", 0)
        if result == "running" and t < self.last_update + 0.08:
            return
        self.last_update = t
        if phase == "touch" and result == "passed":
            self.touch_pass = row.copy()
        lines = [self.title, f"{PHASE_NAMES[phase]}   |   {t:.2f} s"]
        if phase == "approach" and "park_error_m" in row:
            lines.append(f"Position {100 * row['park_error_m']:.1f} cm   |   Heading {math.degrees(row['heading_error_rad']):.1f} deg")
        if "index_box_force_n" in row:
            lines.append(f"Contact {row['index_box_contact_s']:.2f} / {self.hold_seconds:.2f} s   |   {row['index_box_force_n']:.2f} N")
        elif phase in ("raise", "lower") and "lift_m" in row:
            lines.append(f"Lift {100 * row['lift_m']:.1f} / {100 * row['lift_target_m']:.1f} cm")
        if phase == "lower" and self.touch_pass:
            lines.append(f"Verified touch   {self.touch_pass['index_box_contact_s']:.2f} s   |   {self.touch_pass['index_box_force_n']:.2f} N")
        if "assist_active" in row and "tray_load_kg" in row:
            if phase == "release":
                load = row["tray_load_kg"]
                lines.append("Spring OFF  |  Box on tray " + (f"{load:.3f} kg" if load is not None else "N/A"))
                lines.append(f"Inside rim by {row['rim_margin_m'] * 100:.1f} cm")
            else:
                lines.append(f"Spring ON  |  {row['assist_force_n']:.2f} N")
                if phase == "lift_box":
                    lines.append(f"Above table {row['above_table_m'] * 100:.1f} / 5.0 cm")
                elif phase in ("carry", "place"):
                    lines.append(f"Tray center error {100 * row['tray_error_m']:.1f} cm")
        if "sphere_clearance_m" in row:
            state = "ON" if row["assist_active"] else "OFF"
            lines.append(f"Spring {state}  |  Floor clearance {100 * row['sphere_clearance_m']:.1f} cm")
            if phase in ("sphere_drive", "sphere_stop"):
                lines.append(f"Base {row['base_travel_m']:.2f} m  |  Sphere {row['sphere_travel_m']:.2f} m")
            elif phase == "sphere_turn":
                lines.append(f"Loaded turn {row['loaded_turn_deg']:.1f} / 25 deg")
            else:
                lines.append(f"Fingertips L {row['left_contact_n']:.1f} N  |  R {row['right_contact_n']:.1f} N")
        if result == "passed" and phase in ("lower", "release", "sphere_stop"):
            lines.append("Mission complete")
        elif result not in ("passed", "running"):
            lines.append(result.replace("_", " ").upper())
            if row.get("unmet_conditions"):
                lines.append("Check " + ", ".join(row["unmet_conditions"]).replace("_", " "))
        self.window.set_texts((mujoco.mjtFont.mjFONT_SHADOW, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                               "\n".join(lines), ""))

    def finish(self, row):
        if not self.window.is_running():
            return
        self.show(row)
        deadline = time.monotonic() + 2.0
        while self.window.is_running() and time.monotonic() < deadline:
            self.window.sync()
            time.sleep(0.03)
