# 창고 로봇 설정과 외부 모델 연동

주문 파일과 로봇 사양은 별도로 관리한다. 같은 출고 주문을 실행하면서 배터리 팩을 바꾸거나 상체를 교체할 수 있다. 파일 하나에는 R1이나 R2 중 바꿀 로봇만 넣어도 된다.

- [설정 화면](robot-config.html)을 다운로드한 뒤 브라우저에서 열면 입력값을 확인하고 `robots.json`을 저장할 수 있다.
- [배터리 예제](../examples/robots/fleet.json)와 [상체 예제](../examples/robots/modules.json)는 각각 독립적으로 실행된다.
- 다른 프로그램에서 파일을 만들 때는 [JSON Schema 1판](../schemas/robots-v1.schema.json)으로 필드와 단위를 확인하고 아래 검사기를 실행한다. MATLAB용 [내보내기 예제](../examples/robots/exportWarehouseModule.m)도 제공한다.

## 어떤 데이터를 어디에 두는가

| 구분 | 기록할 정보 | 저장 위치 |
|---|---|---|
| 로봇 사양 | 로봇 번호, 배터리 팩, 소비 전력, 장착 위치와 방향 | `robots.json` |
| 기구 형상 | 링크, 관절, 질량, 관성, 시각·충돌 형상 | URDF 또는 MJCF와 로컬 메시 파일 |
| 현재 상태 | 팩별 최근 잔량 | SQLite의 `battery_packs` |
| 작업 이력 | 출고별 사용량과 충전량, 마지막 자세, 판정 | 출고 결과 JSON과 SQLite의 `dispatches` 또는 `failed_runs` |

이 규격은 `run_warehouse.py --stock-db`로 실행하는 MuJoCo 두 로봇 창고에 적용된다. 5~20대 격자 실험과 단일 로봇 실습은 각자의 기존 에너지 모델을 쓴다. 설정 파일을 생략하면 기존 G1 상체와 퍼센트 방식의 배터리를 사용한다.

## 1. JSON을 작성한다

아래는 R1의 배터리와 상체를 모두 바꾸는 예시다. `examples/robots` 폴더에 저장하면 [상체 예제](../examples/robots/modules/column.urdf)를 그대로 읽을 수 있다. 예제 수치는 모의 실험용 가정이다.

```json
{
  "schema_version": 1,
  "robots": {
    "R1": {
      "battery": {
        "pack_id": "PACK-24-01",
        "nominal_voltage_v": 24,
        "capacity_ah": 20,
        "health_pct": 90,
        "initial_soc_pct": 80,
        "low_pct": 25,
        "resume_pct": 85,
        "charge_power_w": 240
      },
      "power": {
        "idle_w": 25,
        "drive_w_per_mps": 210,
        "tow_w_per_mps": 320,
        "turn_w_per_rad_s": 38,
        "lift_w_per_mps": 410
      },
      "upper_body": {
        "format": "urdf",
        "file": "modules/column.urdf",
        "mount_xyz_m": [0, 0, 0],
        "mount_quat_wxyz": [1, 0, 0, 0]
      }
    }
  }
}
```

`battery`와 `power`는 함께 넣거나 함께 생략한다. `upper_body`는 독립적으로 생략할 수 있다. R2도 변경하려면 `robots` 안에 `R2`를 형제 항목으로 추가한다. 존재하지 않는 필드, 중복 키, 지원하지 않는 버전, 중복 팩 번호는 거부한다.

### 배터리와 소비 전력

| 필드 | 의미와 입력 기준 |
|---|---|
| `pack_id` | 실물 팩에 대응하는 고유 번호. 영문자나 숫자로 시작하며 최대 64자다. 영문자, 숫자, 점, 밑줄과 하이픈을 쓸 수 있다. |
| `nominal_voltage_v`, `capacity_ah` | 공칭 전압(V)과 공칭 용량(Ah). 모두 양수다. 용량 20,000 mAh라면 20을 입력한다. |
| `health_pct` | 새 배터리 대비 사용 가능한 용량 비율. 0 초과 100 이하다. |
| `initial_soc_pct` | 이 원장에서 팩을 처음 사용할 때의 잔량. 0~100이다. |
| `low_pct`, `resume_pct` | 충전하러 가는 기준과 복귀 기준. `0 < low_pct < resume_pct ≤ 100`을 지킨다. |
| `charge_power_w` | 손실과 충전 중 자체 소비를 제외하고 팩에 순수하게 들어가는 전력(W). 양수다. |
| `idle_w` | 대기 전력(W). 주행 중에도 포함한다. |
| `drive_w_per_mps`, `tow_w_per_mps` | 주행 및 견인 속도 1 m/s당 추가 전력(W). 견인 중에는 견인 계수를 사용한다. |
| `turn_w_per_rad_s`, `lift_w_per_mps` | 회전 속도 1 rad/s, 승강 속도 1 m/s당 추가 전력(W). 전력과 계수에 음수를 쓸 수 없다. |

유효 용량은 `공칭 V × 공칭 Ah × 건강도 / 100`이다. 예제 R1은 432 Wh이며 잔량 80%에서 345.6 Wh를 사용할 수 있다. 주행 속도와 회전·승강 속도의 절댓값에 각 계수를 곱하고 대기 전력을 더한다. `전력(W) × 경과 시간(초) / 3600`만큼 에너지가 줄어든다. 전압 강하, 온도, 충전 말기 전력 변화 및 배터리 무게 변화는 자동으로 모델링하지 않는다.

예제 R1이 25%에서 85%까지 충전하려면 3,888초가 필요하다. `--check`의 `recharge_s`를 보고 충전이 예상되는 실험은 이동 시간까지 더해 `--timeout 5000`처럼 충분한 모의 시간을 지정한다. 로봇이 충전대 밖에서 0%가 되면 운행을 중단한다.

### 교체와 재개

1. 예제의 팩을 창고에서 처음 쓰면 JSON의 초기 잔량을 사용한다.
2. 같은 원장을 다시 열면 팩 번호에 저장된 최근 확정 잔량을 우선한다. R1과 R2의 팩을 교환하면 잔량도 따라간다. 실제로 바꿀 때는 로봇의 소비 전력 계수는 두고 `battery` 항목만 옮긴다.
3. 새 배터리에는 새 `pack_id`를 준다. 같은 번호로 공칭 전압이나 공칭 용량을 바꾸면 입력 오류가 발생한다. 건강도를 조정하면 기존 잔량 비율을 유지한 채 유효 에너지를 다시 계산한다.
4. `--battery-start 70 80`은 이번 명령의 첫 시뮬레이션에서만 저장값보다 우선한다. 이미 완료한 주문을 다시 조회하면 추가로 소모되지 않는다.
5. 출고 또는 부분 인계와 함께 팩 잔량을 저장한다. 실패 시 새 잔량은 실패 보고서에 남고 재개는 마지막으로 확정된 원장에서 시작한다. 기본 배터리 잔량 `legacy_pct`는 외부 팩과 따로 보존한다.

## 2. 모델 파일을 준비한다

| 입력 | 처리 방법 |
|---|---|
| 기본 상체 유지 | `upper_body`를 생략한다. 기본 G1 설치가 필요하다. |
| URDF | `format`을 `urdf`로 두고 최상위 태그가 `<robot>`인 파일을 지정한다. |
| MJCF | `format`을 `mjcf`로 두고 최상위 태그가 `<mujoco>`인 파일을 지정한다. |
| 메시만 보유 | STL 또는 OBJ를 URDF나 MJCF에서 참조한다. 단위, 질량, 관성, 충돌 형상과 장착 원점을 확인한다. |
| MATLAB의 `rigidBodyTree` | URDF로 내보낸 뒤 검사한다. `.mat`와 `.slx` 파일은 직접 읽지 않는다. |

`file`은 JSON 폴더 기준, 외부 메시는 모델이 있는 폴더 기준으로 지정한다. 각 폴더 내부의 파일만 허용한다. 경로 구분자는 `/`를 사용한다. `package://` 경로를 쓴 경우 패키지에서 메시를 꺼내 모델 아래에 두고 상대경로로 고친다. 파일명이 같은 서로 다른 메시, 외부 텍스처 파일, 플러그인, 별도 포함 파일 및 자산 폴더 지시자는 지원하지 않는다. 신뢰할 수 있는 출처의 모델을 사용한다.

```text
robot-kit/
  robots.json
  modules/
    upper.urdf
    meshes/
      housing.stl
```

`mount_xyz_m`는 승강대의 기존 장착점에서 본 로컬 변위 [x, y, z]다. +x는 전방, +y는 좌측, +z는 위쪽이다. `mount_quat_wxyz`는 w, x, y, z 순서의 단위 쿼터니언이다. 두 값을 생략하면 원점과 회전 없음으로 처리한다.

**지원 범위**는 기존 궤도 차체의 상체 교체다. 하나의 루트와 양의 질량이 있는 고정 모듈을 부착한다. 가동 관절, 구동기, 별도 카메라·센서, 텐던, 등식 제약, 키프레임이 있으면 조립을 거부한다. 기존 구동부·카메라·피킹 도구·카트 연결점과 제어기는 유지한다. [MuJoCo의 URDF 지원 범위](https://mujoco.readthedocs.io/en/stable/modeling.html#urdf-extensions)도 확인한다.

전체 로봇을 새로 연결하려면 먼저 `--inspect`로 모델에 있는 링크와 관절을 조사한다. 다음 버전의 제어기에는 차체 구동 방식, 바퀴 반경과 간격, 관절별 위치·속도·토크 제한, 카메라와 공구 기준 좌표, 집기 방식, 정지 조건을 연결해야 한다. 이 항목들은 현재 JSON에 넣지 않는다. 모델 로딩만으로 실제 동작 호환성을 판단할 수 없다.

### MATLAB에서 내보내기

MATLAB Robotics System Toolbox의 [exportrobot 공식 설명](https://kr.mathworks.com/help/robotics/ref/exportrobot.html)을 기준으로 작성했다. 아래 예제에서 `robotRBT`는 MATLAB 작업 공간의 `rigidBodyTree` 객체다. MATLAB R2023b 이상을 기준으로 하며 이 프로젝트에서 MATLAB 실행은 검증하지 않았다.

```matlab
exportrobot(robotRBT, OutputFileName="robot.urdf")
```

메시까지 묶어서 전달할 때는 `ExportMesh=true`를 사용한다. 생성된 압축 파일은 풀고 메시의 형식과 참조 경로를 확인한다. 고정 상체만 있는 경우 저장소 루트에서 다음 함수를 사용할 수 있다.

```matlab
addpath("examples/robots")
exportWarehouseModule(robotRBT, "robot-kit")
```

이 함수는 새 폴더에 `upper.urdf`와 R1용 `robots.json`을 만든다. 배터리는 예제값이다. 외부 메시가 있다면 별도로 복사하고 상대경로를 맞춘다. R2는 기본 G1을 사용한다.

## 3. 출고 전에 입력을 검사한다

저장소 루트에서 실행한다. 외부 상체만 두 개 사용하는 예제는 G1을 설치하지 않고 조립할 수 있다.

```sh
python -m pip install -r requirements.txt
python twin/robot_config.py --inspect examples/robots/modules/column.urdf
python twin/robot_config.py --check examples/robots/fleet.json
python twin/robot_config.py --check examples/robots/modules.json --assemble
```

`--inspect`는 모델의 몸체와 관절 이름, 질량, 고정 모듈 조건을 출력한다. `--check`는 JSON과 지정한 외부 모델을 검사한다. `--assemble`은 실제 창고 장면을 구성하고 상체를 포함한 로봇 전체 질량을 출력한다. 세 명령은 재고를 변경하지 않는다. 조립 통과 후에도 실제 주문으로 시야 가림, 질량 변화에 따른 조향 및 충돌을 확인해야 한다.

## 4. 같은 주문으로 비교한다

기본 상체 시험에는 [G1 준비 절차](../README.md#준비)가 필요하다. 두 실험에 서로 다른 새 DB를 사용해야 이전 출고 내역이 결과에 영향을 주지 않는다.

```sh
python twin/sector_stock.py --db battery-test.sqlite3 init --demo
python twin/run_warehouse.py --stock-db battery-test.sqlite3 --pick-orders examples/shipping-orders.json --ship-date 2027-03-04 --robot-config examples/robots/fleet.json
python twin/sector_stock.py --db battery-test.sqlite3 batteries

python twin/sector_stock.py --db module-test.sqlite3 init --demo
python twin/run_warehouse.py --stock-db module-test.sqlite3 --pick-orders examples/shipping-orders.json --ship-date 2027-03-04 --robot-config examples/robots/modules.json
```

| Windows 모의 시험 | 확인 결과 |
|---|---|
| 기존 G1과 개별 배터리 | 화물 2개 출고, 로봇 간 접촉 0회, 375.59초 |
| R1 팩 | 80%에서 77.843%로 감소, 9.318167 Wh 사용 |
| R2 팩 | 70%에서 69.1538%로 감소, 6.092897 Wh 사용 |
| 외부 고정 상체 | URDF 모듈 8 kg, MJCF 모듈 10 kg, 조립 후 각각 33.14 kg와 35.14 kg |
| 외부 상체와 기본 배터리 | 화물 2개 출고, 로봇 간 접촉 0회, 371.39초 |

위 결과는 저장소에 넣은 두 샘플 모델과 해당 주문에 한정된다. 별도 프로그램은 표준 출력의 `batteries.R1`과 `batteries.R2`에서 팩 번호, 잔량, 사용량, 충전량을 읽을 수 있다. 원장 조회 명령은 모든 사용자 팩의 최근 확정 잔량을 `packs` 배열로 출력한다.
