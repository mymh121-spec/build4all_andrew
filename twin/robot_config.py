"""로봇 JSON과 외부 상체 모델을 재고 변경 없이 검사한다."""
import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path, PureWindowsPath
import xml.etree.ElementTree as ET

import mujoco
from jsonschema import Draft202012Validator

from fleet_battery import Pack, Power

SCHEMA = Path(__file__).resolve().parents[1] / "schemas" / "robots-v1.schema.json"


def unique_pairs(pairs):
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ValueError(f"중복된 키입니다. {key}")
        obj[key] = value
    return obj


def finite(value):
    n = float(value)
    if not math.isfinite(n):
        raise ValueError("유한한 숫자만 입력하세요.")
    return n


def local_file(directory, name):
    if not name or PureWindowsPath(name).anchor or ":" in name or "\\" in name:
        raise ValueError(f"상대경로를 /로 구분하세요. {name}")
    path = (directory / name).resolve()
    if not path.is_relative_to(directory) or not path.is_file():
        raise ValueError(f"폴더 안에서 파일을 찾을 수 없습니다. {name}")
    return path


@dataclass(frozen=True)
class Module:
    xml: str
    assets: dict
    xyz: tuple
    quat: tuple

    def spec(self):
        return mujoco.MjSpec.from_string(self.xml, assets=self.assets)


def read_model(path, kind=None, xyz=(0, 0, 0), quat=(1, 0, 0, 0)):
    """외부 경로는 명시한 로컬 자산으로만 해석한다. 모델 자체는 신뢰하는 출처에서 받는다."""
    path = Path(path).resolve()
    if not math.isclose(math.hypot(*quat), 1., abs_tol=1e-6):
        raise ValueError("장착 회전은 길이 1인 쿼터니언이어야 합니다.")
    xml = path.read_text(encoding="utf-8-sig")
    if "<!DOCTYPE" in xml or "<!ENTITY" in xml:
        raise ValueError("외부 선언이 없는 XML을 사용하세요.")
    try:
        root = ET.fromstring(xml)
    except ET.ParseError as error:
        raise ValueError(f"모델 XML을 확인하세요. {error}") from error
    actual = {"robot": "urdf", "mujoco": "mjcf"}.get(root.tag)
    if actual is None or (kind and kind != actual):
        raise ValueError("지정한 형식과 URDF 또는 MJCF의 최상위 태그가 일치하지 않습니다.")
    if actual == "urdf":
        options = root.find("mujoco")
        if options is None:
            options = ET.SubElement(root, "mujoco")
    else:
        options = root
    compiler = options.find("compiler")
    if compiler is None:
        compiler = ET.SubElement(options, "compiler")
    compiler.set("fusestatic", "false")
    compiler.set("discardvisual", "false")
    compiler.set("strippath", "false")
    assets = {}
    for element in root.iter():
        if element.tag in ("include", "plugin", "extension", "attach", "model"):
            raise ValueError(f"별도 포함 파일과 확장 기능은 지원하지 않습니다. {element.tag}")
        if any(element.get(key) for key in ("assetdir", "meshdir", "texturedir")):
            raise ValueError("자산 폴더 대신 각 메시 파일에 상대경로를 지정하세요.")
        for key in ("filename", "file"):
            if key not in element.attrib:
                continue
            filename = element.get(key)
            if element.tag != "mesh":
                raise ValueError("외부 파일은 메시만 지원합니다.")
            asset = local_file(path.parent, filename)
            if asset.suffix.lower() not in (".stl", ".obj"):
                raise ValueError(f"STL 또는 OBJ 메시를 사용하세요. {asset.name}")
            payload = asset.read_bytes()
            if asset.name in assets and assets[asset.name] != payload:
                raise ValueError(f"메시 파일 이름이 중복됩니다. {asset.name}")
            assets[asset.name] = payload
            element.set(key, asset.name)
    module = Module(ET.tostring(root, encoding="unicode"), assets, tuple(xyz), tuple(quat))
    try:
        model = module.spec().compile()
    except (ValueError, RuntimeError) as error:
        raise ValueError(f"MuJoCo가 모델을 구성하지 못했습니다. {error}") from error
    mass = float(sum(model.body_mass[1:]))
    compatible = (model.nbody > 1 and sum(model.body_parentid[1:] == 0) == 1
                  and model.njnt == model.nu == model.neq == model.ntendon == 0
                  and model.ngeom > 0 and not any(model.geom_bodyid == 0)
                  and model.ncam == model.nsensor == model.nkey == 0
                  and math.isfinite(mass) and mass > 0)
    info = dict(format=actual, mass_kg=mass, bodies=[model.body(i).name for i in range(1, model.nbody)],
                joints=[model.joint(i).name for i in range(model.njnt)], fixed_module=bool(compatible))
    return module, info


@dataclass(frozen=True)
class Profile:
    battery: Pack | None = None
    upper: Module | None = None


def load_profiles(file):
    file = Path(file).resolve()
    raw = json.loads(file.read_text(encoding="utf-8-sig"), object_pairs_hook=unique_pairs,
                     parse_float=finite, parse_int=finite, parse_constant=finite)
    schema = json.loads(SCHEMA.read_text(encoding="utf8"))
    error = next(Draft202012Validator(schema).iter_errors(raw), None)
    if error:
        raise ValueError(f"로봇 설정 {error.json_path}의 형식 또는 값을 확인하세요. "
                         f"검사 항목 {error.validator} {error.validator_value}")
    profiles, ids = {}, set()
    for robot, values in raw["robots"].items():
        pack = upper = None
        if "battery" in values:
            pack = Pack(**values["battery"], power=Power(**values["power"]))
            if pack.pack_id in ids:
                raise ValueError("같은 배터리 팩을 두 로봇에 동시에 지정할 수 없습니다.")
            ids.add(pack.pack_id)
        if "upper_body" in values:
            part = values["upper_body"]
            path = local_file(file.parent, part["file"])
            upper, info = read_model(path, part["format"], part.get("mount_xyz_m", (0, 0, 0)),
                                     part.get("mount_quat_wxyz", (1, 0, 0, 0)))
            if not info["fixed_module"]:
                raise ValueError(f"{robot} 상체에는 양의 질량을 가진 단일 고정 모듈이 필요합니다. "
                                 "관절과 구동기를 포함한 모델은 --inspect로 먼저 확인하세요.")
        profiles[robot] = Profile(pack, upper)
    return profiles


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    choice = parser.add_mutually_exclusive_group(required=True)
    choice.add_argument("--check", type=Path, help="로봇 설정 JSON 검사")
    choice.add_argument("--inspect", type=Path, help="외부 모델의 질량과 관절 조회")
    parser.add_argument("--assemble", action="store_true", help="실제 창고 장면의 두 로봇 조립 검사")
    args = parser.parse_args()
    try:
        if args.inspect:
            if args.assemble:
                parser.error("--assemble은 --check와 함께 사용하세요.")
            _, report = read_model(args.inspect)
        else:
            profiles = load_profiles(args.check)
            report = {}
            for robot in ("R1", "R2"):
                config = profiles.get(robot, Profile())
                battery = config.battery
                report[robot] = dict(upper_body="외부 상체" if config.upper else "기본 G1",
                                     pack_id=battery.pack_id if battery else None,
                                     usable_wh=battery.energy_wh if battery else None)
                if battery:
                    report[robot].update(initial_wh=round(battery.energy_wh * battery.initial_soc_pct / 100, 5),
                                         recharge_s=round(36 * battery.energy_wh *
                                             (battery.resume_pct - battery.low_pct) / battery.charge_power_w, 3))
            if args.assemble:
                from fleet_scene import build_fleet
                model = build_fleet([], profiles=profiles)
                for robot in ("R1", "R2"):
                    report[robot]["total_mass_kg"] = round(float(model.body(robot + "_base").subtreemass[0]), 6)
        print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    except (ValueError, OSError, OverflowError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
