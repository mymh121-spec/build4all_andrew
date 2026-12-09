"""물류센터 디지털 트윈 장면 생성: 궤도형(soft suspension) 베이스 + Unitree G1 상체 + 비정형 물체.

MuJoCo Menagerie의 G1(손 포함)에서 다리를 제거하고, 직접 만든 궤도 베이스 위에 얹는다.
사전 준비: third_party/mujoco_menagerie 에 Menagerie가 있어야 한다 (README 참고).
"""
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parent.parent
G1_XML = ROOT / "third_party" / "mujoco_menagerie" / "unitree_g1" / "g1_with_hands.xml"

# 베이스 이동 파라미터
WHEEL_X = (-0.30, -0.10, 0.10, 0.30)   # 한쪽 궤도의 로드휠 x 위치
TRACK_Y = 0.36                           # 궤도 중심의 y 오프셋
WHEEL_R = 0.10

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

    <!-- 선반(작업대) -->
    <body name="table" pos="1.05 0 0">
      <geom type="box" pos="0 0 0.275" size="0.30 0.55 0.275" rgba="0.55 0.45 0.3 1"/>
    </body>
    <!-- 목적지 선반(오른쪽) -->
    <body name="shelf" pos="0.55 -0.95 0">
      <geom type="box" pos="0 0 0.20" size="0.30 0.30 0.20" rgba="0.35 0.45 0.6 1"/>
    </body>

    <!-- 궤도 베이스 -->
    <body name="base" pos="-0.4 0 0.22">
      <freejoint name="base_free"/>
      <geom name="chassis" type="box" size="0.38 0.30 0.09" density="350" rgba="0.2 0.25 0.3 1"/>
      <site name="mount" pos="0.0 0 0.09"/>
      <site name="base_imu" pos="0 0 0"/>
      <!-- 궤도 벨트(시각용) -->
      <geom type="box" pos="0 {TRACK_Y} -0.12" size="0.46 0.07 0.11" contype="0" conaffinity="0" rgba="0.1 0.1 0.1 1"/>
      <geom type="box" pos="0 {-TRACK_Y} -0.12" size="0.46 0.07 0.11" contype="0" conaffinity="0" rgba="0.1 0.1 0.1 1"/>
      WHEELS
    </body>

    OBJECTS
  </worldbody>
  <actuator>
    ACTUATORS
  </actuator>
  <sensor>
    <framepos name="base_pos" objtype="site" objname="base_imu"/>
    <framelinvel name="base_vel" objtype="site" objname="base_imu"/>
    <gyro name="base_gyro" site="base_imu"/>
  </sensor>
</mujoco>
"""


def _wheels():
    xml, act = [], []
    for side, sy in (("L", TRACK_Y), ("R", -TRACK_Y)):
        for i, x in enumerate(WHEEL_X):
            n = f"{side}{i}"
            # 슬라이드 조인트 + 스프링/댐퍼 = 물렁한 서스펜션
            xml.append(f"""
      <body name="susp_{n}" pos="{x} {sy} -0.12">
        <inertial pos="0 0 0" mass="0.5" diaginertia="0.001 0.001 0.001"/>
        <joint name="susp_{n}" type="slide" axis="0 0 1" range="-0.06 0.05"
               stiffness="2500" damping="180" springref="0"/>
        <body name="wheel_{n}">
          <joint name="drive_{n}" type="hinge" axis="0 1 0" damping="0.2"/>
          <geom type="cylinder" fromto="0 -0.06 0 0 0.06 0" size="{WHEEL_R}" mass="1.5"
                friction="1.0 0.01 0.001" rgba="0.3 0.3 0.3 1"/>
        </body>
      </body>""")
            act.append(f'<velocity name="drive_{n}" joint="drive_{n}" kv="12" ctrlrange="-40 40"/>')
    return "\n".join(xml), "\n".join(act)


def _objects():
    """모양이 제각각인 물체들 (비정형)."""
    z = 0.58  # 선반 위(0.55) 살짝 위에서 떨군다
    return f"""
    <body name="obj_box" pos="1.0 0.30 {z}">
      <freejoint/>
      <geom type="box" size="0.07 0.05 0.04" mass="0.25" rgba="0.8 0.6 0.3 1"/>
    </body>
    <body name="obj_bottle" pos="1.0 0.12 {z}">
      <freejoint/>
      <geom type="cylinder" size="0.032 0.08" mass="0.30" rgba="0.2 0.6 0.9 1"/>
      <geom type="cylinder" pos="0 0 0.10" size="0.015 0.02" mass="0.02" rgba="0.9 0.9 0.9 1"/>
    </body>
    <body name="obj_banana" pos="1.0 -0.05 {z}">
      <freejoint/>
      <geom type="capsule" fromto="-0.07 0 0 0 0.02 0" size="0.02" mass="0.06" rgba="0.95 0.85 0.2 1"/>
      <geom type="capsule" fromto="0 0.02 0 0.07 0 0" size="0.02" mass="0.06" rgba="0.95 0.85 0.2 1"/>
    </body>
    <body name="obj_sack" pos="1.0 -0.25 {z}">
      <freejoint/>
      <geom type="ellipsoid" size="0.09 0.06 0.05" mass="0.35" rgba="0.75 0.55 0.45 1"/>
    </body>
    <body name="obj_bracket" pos="1.1 0.0 {z}">
      <freejoint/>
      <geom type="box" pos="0 0 0" size="0.06 0.015 0.015" mass="0.1" rgba="0.5 0.5 0.55 1"/>
      <geom type="box" pos="0.045 0 0.04" size="0.015 0.015 0.04" mass="0.1" rgba="0.5 0.5 0.55 1"/>
    </body>
    """


def load_upper_body():
    """G1에서 다리·자유관절·키프레임을 제거하고 상체만 남긴다."""
    spec = mujoco.MjSpec.from_file(str(G1_XML))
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
    return spec


def build(mount_z=0.08):
    wheels, acts = _wheels()
    xml = (WORLD_XML.replace("WHEELS", wheels)
           .replace("ACTUATORS", acts)
           .replace("OBJECTS", _objects()))
    world = mujoco.MjSpec.from_string(xml)
    g1 = load_upper_body()
    site = world.site("mount")
    site.pos = [0.0, 0.0, mount_z]
    world.attach(g1, site=site, prefix="g1_")
    return world.compile(), world


if __name__ == "__main__":
    model, _ = build()
    print("OK: nq", model.nq, "nu", model.nu, "nbody", model.nbody)
