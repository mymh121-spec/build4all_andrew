"""물류센터 디지털 트윈 장면 생성: 궤도형(soft suspension) 베이스 + Unitree G1 상체 + 비정형 물체.

MuJoCo Menagerie의 G1(손 포함)에서 다리를 제거하고, 직접 만든 궤도 베이스 위에 얹는다.
사전 준비: third_party/mujoco_menagerie 에 Menagerie가 있어야 한다 (README 참고).
"""
from pathlib import Path

import mujoco
from aisle_layout import AISLE_Y, CARGO_LAYOUTS, DEFAULT_RACK_HEIGHT_M, TURN_X, RackHeightError, cargo_position, warehouse_racks
from cargo_model import CargoModelError, load_cargo

ROOT = Path(__file__).resolve().parent.parent
G1_XML = ROOT / "third_party" / "mujoco_menagerie" / "unitree_g1" / "g1_with_hands.xml"

# 베이스 이동 파라미터
WHEEL_X = (-0.21, -0.07, 0.07, 0.21)
TRACK_Y = 0.21                    # 차동 구동 계산에도 사용하는 좌우 궤도 중심 오프셋 [m]
WHEEL_R = 0.065
TRACK_HALF_WIDTH = 0.04
WHEEL_DROP = 0.113                # 서스펜션 무부하 상태에서 차체 중심과 차축 사이의 높이 [m]
LIFT_TRAVEL = 0.25  # 리프트의 최대 변위 [m]
TABLE_TOP = 0.55
SPHERE_RADIUS = 0.25
# 범퍼 앞쪽의 차체 높이 3점과 하단 4 cm 간격 13점 (이름, 좌우 위치, 차체 기준 높이).
FRONT_RAYS = (("left", TRACK_Y, 0.0), ("center", 0.0, 0.0), ("right", -TRACK_Y, 0.0)) + tuple(
    (f"low_{i}", (i - 6) * 0.04, -0.095) for i in range(13))

WORLD_XML = f"""
<mujoco model="warehouse">
  <compiler angle="radian"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"/>
  <visual>
    <global offwidth="1280" offheight="720"/>
    <headlight diffuse="0.7 0.7 0.7" ambient="0.4 0.4 0.4"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.75 0.85 0.95" rgb2="0.35 0.4 0.5" width="256" height="256"/>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.55 0.55 0.55" rgb2="0.5 0.5 0.5" width="256" height="256"/>
    <material name="floor" texture="grid" texrepeat="8 8" reflectance="0.05"/>
  </asset>
  <default>
    <geom friction="1.2 0.02 0.002"/>
  </default>
  <worldbody>
    <light pos="0 0 4" dir="0 0 -1" diffuse="0.6 0.6 0.6"/>
    <geom name="floor" type="plane" size="6 6 0.1" material="floor"/>

    FURNITURE

    <!-- 궤도 베이스 -->
    <body name="base" pos="-0.4 0 {WHEEL_R + WHEEL_DROP}">
      <freejoint name="base_free"/>
      <geom name="chassis" type="box" size="0.23 0.16 0.055" mass="16" rgba="0.2 0.25 0.3 1"/>
      <site name="lift_anchor" pos="0 0 0.04"/>
      <body name="carriage">
        <joint name="lift" type="slide" axis="0 0 1" range="0 {LIFT_TRAVEL}" damping="100"/>
        <geom type="box" pos="0 0 0.065" size="0.13 0.12 0.015" mass="1"
              contype="0" conaffinity="0" rgba="0.55 0.60 0.64 1"/>
        <site name="mount" pos="0 0 0.08"/>
      </body>
      <site name="base_imu" pos="0 0 0"/>
      FRONT_SITES
      WHEELS
    </body>

    OBJECTS
  </worldbody>
  <tendon>
    <spatial name="lift_column" width="0.055" rgba="0.6 0.65 0.7 1">
      <site site="lift_anchor"/><site site="mount"/>
    </spatial>
  </tendon>
  <actuator>
    ACTUATORS
    <position name="lift" joint="lift" kp="30000" kv="1100" ctrlrange="0 {LIFT_TRAVEL}" forcerange="-900 900"/>
  </actuator>
  <sensor>
    FRONT_RANGES
    <framepos name="base_pos" objtype="site" objname="base_imu"/>
    <framelinvel name="base_vel" objtype="site" objname="base_imu"/>
    <gyro name="base_gyro" site="base_imu"/>
    <jointpos name="lift_height" joint="lift"/>
  </sensor>
</mujoco>
"""

WORKSTATION = f"""
    <!-- 선반(작업대) -->
    <body name="table" pos="1.05 0 0">
      <geom type="box" pos="0 0 {TABLE_TOP / 2}" size="0.30 0.55 {TABLE_TOP / 2}" rgba="0.55 0.45 0.3 1"/>
    </body>
    <!-- 목적지 선반(오른쪽) -->
    <body name="shelf" pos="0.55 -0.95 0">
      <geom type="box" pos="0 0 0.20" size="0.30 0.30 0.20" rgba="0.35 0.45 0.6 1"/>
    </body>

"""


def _wheels():
    xml, act = [], []
    for side, sy in (("L", TRACK_Y), ("R", -TRACK_Y)):
        for i, x in enumerate(WHEEL_X):
            n = f"{side}{i}"
            belt = ""
            if i == 1:
                # 벨트 외형은 회전하지 않는 서스펜션을 따라간다. 질량과 바닥 접촉은 실제 로드휠에 둔다.
                visual = 'contype="0" conaffinity="0" mass="0" rgba="0.12 0.14 0.16 1"'
                width = TRACK_HALF_WIDTH - 0.002
                belt = f'<geom type="box" pos="{-x} 0 0" size="{WHEEL_X[-1]} {width} {WHEEL_R}" {visual}/>'
                for end in (WHEEL_X[0], WHEEL_X[-1]):
                    belt += (f'<geom type="cylinder" fromto="{end-x} {-width} 0 {end-x} {width} 0" '
                             f'size="{WHEEL_R}" {visual}/>')
            # 슬라이드 조인트 + 스프링/댐퍼 = 물렁한 서스펜션
            xml.append(f"""
      <body name="susp_{n}" pos="{x} {sy} {-WHEEL_DROP}">
        <inertial pos="0 0 0" mass="0.25" diaginertia="0.0003 0.0003 0.0003"/>
        <joint name="susp_{n}" type="slide" axis="0 0 1" range="-0.022 0.025"
               stiffness="6000" damping="135" springref="0"/>
        {belt}
        <body name="wheel_{n}">
          <joint name="drive_{n}" type="hinge" axis="0 1 0" damping="0.2"/>
          <geom type="cylinder" fromto="0 {-TRACK_HALF_WIDTH} 0 0 {TRACK_HALF_WIDTH} 0" size="{WHEEL_R}" mass="0.65"
                friction="1.0 0.01 0.001" rgba="0.22 0.24 0.26 1"/>
        </body>
      </body>""")
            act.append(f'<velocity name="drive_{n}" joint="drive_{n}" kv="12" ctrlrange="-40 40"/>')
    return "\n".join(xml), "\n".join(act)


def _objects():
    """모양이 제각각인 물체들 (비정형)."""
    gap = 0.003  # 각 물체의 최저점과 지지면 사이의 초기 간격 [m]
    bottom = TABLE_TOP + gap
    return f"""
    <body name="obj_box" pos="0.824 0.15 {bottom + 0.04}">
      <freejoint/>
      <geom type="box" size="0.07 0.05 0.04" mass="0.25" rgba="0.8 0.6 0.3 1"/>
    </body>
    <body name="obj_bottle" pos="1.0 0.12 {bottom + 0.08}">
      <freejoint/>
      <geom type="cylinder" size="0.032 0.08" mass="0.30" rgba="0.2 0.6 0.9 1"/>
      <geom type="cylinder" pos="0 0 0.10" size="0.015 0.02" mass="0.02" rgba="0.9 0.9 0.9 1"/>
    </body>
    <body name="obj_banana" pos="1.0 -0.05 {bottom + 0.02}">
      <freejoint/>
      <geom type="capsule" fromto="-0.07 0 0 0 0.02 0" size="0.02" mass="0.06" rgba="0.95 0.85 0.2 1"/>
      <geom type="capsule" fromto="0 0.02 0 0.07 0 0" size="0.02" mass="0.06" rgba="0.95 0.85 0.2 1"/>
    </body>
    <body name="obj_sack" pos="1.0 -0.25 {bottom + 0.05}">
      <freejoint/>
      <geom type="ellipsoid" size="0.09 0.06 0.05" mass="0.35" rgba="0.75 0.55 0.45 1"/>
    </body>
    <body name="obj_bracket" pos="1.1 0.0 {bottom + 0.015}">
      <freejoint/>
      <geom type="box" pos="0 0 0" size="0.06 0.015 0.015" mass="0.1" rgba="0.5 0.5 0.55 1"/>
      <geom type="box" pos="0.045 0 0.04" size="0.015 0.015 0.04" mass="0.1" rgba="0.5 0.5 0.55 1"/>
    </body>
    <!-- 30 x 20 cm 금속 빵 트레이. 다섯 충돌 형상 사이의 내부 공간은 비어 있다. -->
    <body name="obj_tray" pos="1.14 0.37 {bottom + 0.003}">
      <freejoint/>
      <geom name="tray_floor" type="box" size="0.15 0.10 0.003" mass="0.20" rgba="0.62 0.68 0.72 1"/>
      <geom name="tray_front" type="box" pos="-0.147 0 0.015" size="0.003 0.10 0.012" mass="0.02" rgba="0.79 0.82 0.85 1"/>
      <geom name="tray_back" type="box" pos="0.147 0 0.015" size="0.003 0.10 0.012" mass="0.02" rgba="0.79 0.82 0.85 1"/>
      <geom name="tray_left" type="box" pos="0 0.097 0.015" size="0.144 0.003 0.012" mass="0.03" rgba="0.79 0.82 0.85 1"/>
      <geom name="tray_right" type="box" pos="0 -0.097 0.015" size="0.144 0.003 0.012" mass="0.03" rgba="0.79 0.82 0.85 1"/>
    </body>
    <body name="obj_sphere" pos="0.66 1.18 {SPHERE_RADIUS + gap}">
      <freejoint/>
      <geom name="cargo_sphere" type="sphere" size="{SPHERE_RADIUS}" mass="1.0" rgba="0.12 0.67 0.55 1"/>
    </body>
    """


# ---------------------------------------------------------------------------
# 5지 손 (직접 모델링). 손목 링크 좌표계: 손가락은 +x로 뻗고, 손바닥 쪽으로 굽는다.
#   왼손은 -y, 오른손은 +y 방향으로 굽는다 (sg = -1 / +1).
#   검지/중지/약지는 각각 근위 관절 1개를 구동하고 원위 관절은 커플링(0.8배).
#   새끼손가락은 독립 구동: 항상 '아래에서 받치는' 갈고리 역할 (HOOK 자세).
# ---------------------------------------------------------------------------
FINGERS = {  # 이름: 손바닥 폭 방향(z) 위치
    "index": 0.033, "middle": 0.011, "ring": -0.011, "pinky": -0.033,
}
PROX, DIST = 0.045, 0.035   # 손가락 마디 길이 [m]
HOOK = 1.3                  # 새끼손가락 지지 자세(굽힘각, rad)


def _rng(sign, mx):
    a, b = sign * mx, 0.0
    return f"{min(a, b):.3f} {max(a, b):.3f}"


def hand_xml(sg):
    """sg: 굽힘 방향의 y 부호 (왼손 -1, 오른손 +1)."""
    body, act, eq = [], [], []
    for name, z in FINGERS.items():
        body.append(f"""
    <body name="{name}_p" pos="0.119 0.005 {z}">
      <joint name="{name}_j1" axis="0 0 1" range="{_rng(sg, 1.6)}"/>
      <geom type="capsule" fromto="0 0 0 {PROX} 0 0" size="0.0095" mass="0.015" rgba="0.85 0.85 0.88 1"/>
      <body name="{name}_d" pos="{PROX} 0 0">
        <joint name="{name}_j2" axis="0 0 1" range="{_rng(sg, 1.4)}"/>
        <geom type="capsule" fromto="0 0 0 {DIST} 0 0" size="0.0092" mass="0.01" rgba="0.3 0.3 0.35 1"/>
        <site name="{name}_tip" pos="{DIST + 0.008} 0 0" size="0.004"/>
      </body>
    </body>""")
        act.append(f'<position name="{name}" joint="{name}_j1" kp="3" kv="0.08" '
                   f'ctrlrange="{_rng(sg, 1.6)}" forcerange="-3 3"/>')
        eq.append(f'<joint joint1="{name}_j2" joint2="{name}_j1" polycoef="0 0.8 0 0 0"/>')
    # 엄지: 손바닥 검지쪽(+z) 가장자리에서 시작, y-z 평면에서 손바닥 쪽으로 감긴다.
    osign = -sg
    body.append(f"""
    <body name="thumb_p" pos="0.08 0 0.046">
      <joint name="thumb_j1" axis="1 0 0" range="{_rng(osign, 1.4)}"/>
      <geom type="capsule" fromto="0 0 0 0.02 0 0.04" size="0.0105" mass="0.02" rgba="0.85 0.85 0.88 1"/>
      <body name="thumb_d" pos="0.02 0 0.04">
        <joint name="thumb_j2" axis="1 0 0" range="{_rng(osign, 1.2)}"/>
        <geom type="capsule" fromto="0 0 0 0.012 0 0.03" size="0.0098" mass="0.012" rgba="0.3 0.3 0.35 1"/>
        <site name="thumb_tip" pos="0.015 0 0.036" size="0.004"/>
      </body>
    </body>""")
    act.append(f'<position name="thumb" joint="thumb_j1" kp="3" kv="0.08" '
               f'ctrlrange="{_rng(osign, 1.4)}" forcerange="-3 3"/>')
    eq.append('<joint joint1="thumb_j2" joint2="thumb_j1" polycoef="0 0.8 0 0 0"/>')
    return f"""
<mujoco>
  <compiler angle="radian"/>
  <default>
    <joint damping="0.02" armature="0.0005"/>
    <geom friction="1.6 0.02 0.002" condim="4"/>
  </default>
  <worldbody>{''.join(body)}
  </worldbody>
  <actuator>{''.join(act)}</actuator>
  <equality>{''.join(eq)}</equality>
</mujoco>"""


def add_hands(spec):
    """G1의 Dex3 3지 손을 지우고 직접 만든 5지 손을 손목에 붙인다."""
    for side, sg in (("left", -1), ("right", 1)):
        for a in list(spec.actuators):
            if f"{side}_hand" in a.name:
                spec.delete(a)
        for b in ("thumb_0", "middle_0", "index_0"):
            spec.delete(spec.body(f"{side}_hand_{b}_link"))
        site = spec.body(f"{side}_wrist_yaw_link").add_site(name=f"{side}_hand_mount", pos=[0, 0, 0])
        spec.attach(mujoco.MjSpec.from_string(hand_xml(sg)), site=site, prefix=f"{side[0]}h_")


def load_upper_body():
    """G1에서 다리·자유관절·키프레임을 제거하고 상체만 남긴다. 손은 5지 손으로 교체."""
    if not G1_XML.is_file():
        raise FileNotFoundError(f"G1 모델을 찾을 수 없습니다. README의 준비 절차를 확인하세요. {G1_XML}")
    # Python이 파일을 열고 MuJoCo에는 상대 에셋 이름만 전달한다 (Windows 한글 경로 지원).
    spec = mujoco.MjSpec.from_string(G1_XML.read_text(encoding="utf-8"))
    for a in list(spec.actuators):
        if any(k in a.name for k in ("hip", "knee", "ankle")):
            spec.delete(a)
    for k in list(spec.keys):
        spec.delete(k)
    pelvis = spec.body("pelvis")
    pelvis.pos = [0.0, 0.0, 0.0]  # 원래 서 있는 높이 오프셋 제거
    for j in list(pelvis.joints):
        spec.delete(j)
    for leg in ("left_hip_pitch_link", "right_hip_pitch_link"):
        spec.delete(spec.body(leg))
    add_hands(spec)
    mesh_dir = G1_XML.parent / spec.meshdir
    used_meshes = {geom.meshname for geom in spec.geoms}
    for mesh in list(spec.meshes):
        if mesh.name not in used_meshes:
            spec.delete(mesh)
    spec.assets = {mesh.file: (mesh_dir / mesh.file).read_bytes() for mesh in spec.meshes}
    return spec


def build(mount_z=0.08, *, four_aisles=False, rack_height_m=None, cargo_layout="centered", cargo_model=None):
    if rack_height_m is not None and not four_aisles:
        raise RackHeightError("--rack-height-m requires --four-aisles")
    if not four_aisles and cargo_layout != "centered":
        raise ValueError("--cargo-layout requires --four-aisles")
    if cargo_model is not None and (not four_aisles or cargo_layout == "empty"):
        raise CargoModelError("--cargo-model requires --four-aisles with a non-empty cargo layout")
    if cargo_layout not in CARGO_LAYOUTS:
        raise ValueError(f"unknown cargo layout: {cargo_layout}")
    height = DEFAULT_RACK_HEIGHT_M if rack_height_m is None else rack_height_m
    wheels, acts = _wheels()
    sites, sensors = [], []
    if four_aisles:
        for name, y, z in FRONT_RAYS:
            sites.append(f'<site name="front_{name}" pos="0.28 {y} {z}" zaxis="1 0 0" size="0.003" group="4"/>')
            sensors.append(f'<rangefinder name="range_{name}" site="front_{name}"/>')
    xml = (WORLD_XML.replace("WHEELS", wheels)
           .replace("FRONT_SITES", "\n".join(sites))
           .replace("FRONT_RANGES", "\n".join(sensors))
           .replace("ACTUATORS", acts)
           .replace("FURNITURE", warehouse_racks(height, "empty" if cargo_model is not None else cargo_layout)
                    if four_aisles else WORKSTATION)
           .replace("OBJECTS", "" if four_aisles else _objects()))
    world = mujoco.MjSpec.from_string(xml)
    if cargo_model is not None:
        cargo, low, high, com = load_cargo(cargo_model)
        position = cargo_position(height, cargo_layout, low, high, com[1])
        world.attach(cargo, frame=world.worldbody.add_frame(pos=position), prefix="rack_top_")
    if four_aisles:
        world.body("base").pos = [-TURN_X, AISLE_Y[0], WHEEL_R + WHEEL_DROP]
        world.geom("floor").size = [12, 9, 0.1]
        world.material("floor").reflectance = 0.0
    g1 = load_upper_body()
    site = world.site("mount")
    site.pos = [0.0, 0.0, mount_z]
    world.attach(g1, site=site, prefix="g1_")
    return world.compile(), world


if __name__ == "__main__":
    model, _ = build()
    print("OK: nq", model.nq, "nu", model.nu, "nbody", model.nbody)
