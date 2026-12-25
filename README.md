# build4all_andrew

[실행 환경과 의존성 안내](ENVIRONMENT.md) · 필수 프로그램, 선택 기능, API 키, 설치 확인

BUILD 4 ALL 해커톤 프로젝트: **물류센터 모바일 휴머노이드 디지털 트윈** (MuJoCo).
하드웨어 없이 로봇 제어를 실습하는 프로젝트다. 로드휠 8개가 달린 궤도형 베이스에 Unitree G1 상체와 직접 만든 5지 손을 얹었다. 로봇이 작업대에서 0.250 kg 상자를 들어 선반의 빵 트레이에 내려놓는다. 손끝 접촉부터 보조력을 끈 뒤 트레이가 받는 하중까지 화면에서 확인할 수 있다. [실제 시뮬레이션 영상 · 44초 MP4](docs/media/bread-tray-transfer.mp4)

- 제출 마감은 2026년 12월 13일 오후 1시(한국시간)다. 제출물은 3분 이내 시연 영상과 프로젝트 설명이다. [BUILD 4 ALL 제출 안내](https://build4all.devpost.com/#requirements)
- 심사 기준: [JUDGING_CRITERIA.md](JUDGING_CRITERIA.md)

**제출용 시연 영상(1분 24초)**에서 학생이 B행 주문을 입력하고, 두 로봇이 품목을 판독하고, 목적지 QR 확인 후 네 개를 반출하는 과정을 볼 수 있다. 별도 비교 장면에서는 선반 주소가 맞아도 다른 품목이면 그 칸을 보류한다. [설치 없이 영상 보기](https://mymh121-spec.github.io/build4all_andrew/) · [한국어 실습](https://mymh121-spec.github.io/build4all_andrew/dispatch-lab.html?lang=ko) · [English lesson](https://mymh121-spec.github.io/build4all_andrew/dispatch-lab.html?lang=en) · [영문 제출 설명](docs/SUBMISSION.md)

어깨 외폭이 약 36 cm인 상체에 맞춰 궤도 베이스를 길이 55 cm, 폭 50 cm로 줄였다. [같은 시점에서 본 수정 전후](docs/media/base-proportions.jpg)

두 번째 시연에서는 바닥에 놓인 지름 50 cm 구를 양손으로 들어 올리고, 궤도로 방향을 바꿔 1 m 운반한다. [구 적재 주행 · 27초 MP4](docs/media/sphere-carry.mp4)

[두 로봇 라벨 판독 실습](docs/dispatch-lab.html)에서 잘못 놓인 물건과 읽을 수 없는 라벨을 비교할 수 있다. [사진 상자 SKU 등록과 여러 카트 분할](docs/FLEET.md#사진으로-만든-상자-출고하기)은 사진 도구, 출고 주문표, SQLite와 연결된다.

## 관제 PC에서 로봇 2대와 지게차 2대 지휘하기

[준비](#준비)를 마친 뒤 아래 명령을 실행한다. 시작 화면에서 `1` 또는 `2`로 먼저 입고할 지게차를 선택하고 `Enter`를 누른다. `V`로 창고 전체, 지게차, 로봇, 관제 모니터를 번갈아 볼 수 있다. `P`는 일시 정지와 재개, `X`는 운행 취소다.

```powershell
python.exe twin/control_pc.py --viewer --output real2sim-local/pc-01/report.json
```

다른 터미널에서 `python.exe twin/control_pc.py --pallets`를 실행하면 [팔레트 관제 창](docs/CONTROL_PC.md#pallets)이 열린다. 팔레트별 입고 상태와 이력을 조회하고 검수 결과, 하역 후 남은 수량, 빈 팔레트 회수를 기록한다. 별도 SQLite 장부에 저장하므로 운행이 끝난 뒤에도 확인할 수 있다.

![관제 PC, 선반에서 피킹하는 R1·R2와 입고로의 F1·F2](docs/media/control-pc.png)

PC-01이 R1·R2에 선반과 품목을 지정한다. 두 로봇이 목적지 QR을 확인해 롤테이너에 싣는 동안 F1·F2는 직선 입고로에서 각각 40 kg과 65 kg의 화물을 팔레트째 옮긴다. 이 실습은 새 장면에서 시작하며 기존 SQLite 재고를 변경하지 않는다. [관제 방법과 검증 결과](docs/CONTROL_PC.md) · [관제 명령 예제](examples/control-pc.json)

빈 롤테이너를 접어 회수하고 트럭 상하차까지 진행하려면 `python.exe twin/control_pc.py --dock cycle --viewer`를 실행한다. OUT-A와 OUT-B는 두 칸씩 사용한다. 앞선 운행의 출고품이 남아 있으면 `--dock status`로 확인하고 같은 목적지의 `--dock dispatch`로 먼저 출발시킨다. [도크 명령과 모델 범위](docs/CONTROL_PC.md#dock)

## 복원한 공간에서 로봇 두 대 비교하기

[실행 환경을 준비](#준비)한 뒤 창고 통로에 임시로 놓인 팔레트를 두 로봇이 어떻게 피하는지 비교한다. [랙, 컨베이어, 주차된 지게차와 운반 카트 예제](docs/REAL2SIM.md#창고-통로-예제)도 있다. AHa-3D 복원 결과와 Dust 부품을 가져올 수 있으며 AA-Robotics의 부분 점수 방식을 응용해 상자를 어디까지 옮겼는지 기록한다.

```powershell
python.exe twin/scene_preview.py examples/real2sim/staged-pallet.json --output real2sim-local/sample-view
python.exe twin/robot_benchmark.py --scene examples/real2sim/staged-pallet.json --avoid-fixtures --timeout 195 --output real2sim-local/sample-results
```

## 장애물 우회와 주행 제어기 비교

같은 MuJoCo 궤도 로봇 두 대가 교차로를 지난다. 1.2초에 장애물이 나타나면 두 대가 경로를 다시 찾고 R2가 R1에 양보한다. PID, Pure Pursuit, MPC를 같은 초기 조건에서 실행한다. 아래 명령은 [준비](#준비)를 마친 PC에서 실행할 수 있으며 로컬 LLM이나 API 키가 필요 없다.

```powershell
python.exe twin/drive_model.py
python.exe twin/navigation_lab.py --model real2sim-local/drive/model.json --svg real2sim-local/routes.svg
python.exe twin/robot_probe.py --robot R1 --scene examples/real2sim/staged-pallet.json --avoid-fixtures
```

![세 제어기의 우회 궤적과 로봇 중심 간 거리](docs/media/navigation-comparison.svg)

[출고 실패 기록, 장애물 회피, 제어기 비교와 구동 모델 보정](docs/NAVIGATION.md) · [고정물 분할과 장착 부품 간격 검사](docs/REAL2SIM.md)

## 준비

저장소 루트에서 실행한다. Windows에서 파이썬 3.10.8과 MuJoCo 3.17.0으로 검증했다.

```sh
python -m pip install -r requirements.txt
git clone --filter=blob:none --no-checkout https://github.com/google-deepmind/mujoco_menagerie.git third_party/mujoco_menagerie
git -C third_party/mujoco_menagerie sparse-checkout set unitree_g1
git -C third_party/mujoco_menagerie checkout --detach 526cc497b73413ecd990200b926be9357c6e6b26
```

상체의 원본 모델과 메시 출처는 [MuJoCo Menagerie의 Unitree G1](https://github.com/google-deepmind/mujoco_menagerie/tree/526cc497b73413ecd990200b926be9357c6e6b26/unitree_g1)이다. [모델 라이선스](https://github.com/google-deepmind/mujoco_menagerie/blob/526cc497b73413ecd990200b926be9357c6e6b26/unitree_g1/LICENSE)

## 실행

### 동시에 입고와 출고를 시험할 때

재고 DB를 열면 버전 14로 갱신된다. P-01과 두 로봇을 한 출고 작업이 예약한다.
긴 시뮬레이션 동안 SQLite 쓰기 잠금을 풀어 다른 연결에서도 입고와 예약 밖의 재고 이동이 가능하다.
같은 도크로 새 출고를 시도하면 진행 중이라는 메시지가 표시된다. 작업 종료 후 다시 실행하면 된다.

확정 직전 주문, 카트, 배터리, 피킹 대상과 대체품을 다시 확인한다. 상태가 달라지면 오래된
결과를 반영하지 않는다. 정상 종료와 예외에서는 예약을 해제한다. 프로세스가 강제 종료되면
예약 시점부터 최대 한 시간 뒤 다시 사용할 수 있다. 한 시간을 넘긴 실행은 출고를 확정하지 않는다.

`python -m unittest discover -s tests -p test_fleet.py -k LedgerTest -v`로 두 연결 사이의
입고, 재고 이동, 중복 출고 방지와 장애 복구를 검사한다.

### 로봇 두 대로 섹터를 읽고 출고하기

혼합 주문 예제에서는 두 로봇이 긴 상자 두 개, 홈 트레이에 담은 원통 한 개, 맨원통 한 개를 B행 롤테이너에 싣는다. 맨원통은 양쪽 손가락의 접촉력을 확인해 집고, 트레이에서는 내용물에 붙은 태그를 읽는다. [혼합 출고 영상](docs/media/mixed-dispatch.mp4) · [입고·실행·촬영 방법](docs/FLEET.md#혼합-화물-출고)

동쪽 팔레트에서 통로 안을 바라본 기준으로 왼쪽을 L, 오른쪽을 R로 표시한다. 예를 들어 `1-R-1-1`과 `2-L-1-1`은 같은 2번 랙의 서로 다른 면이다. 각 면의 두 섹터에는 1~3단 명패가 각각 있다. 선반 높이는 0.18 m, 1.10 m, 2.00 m다. 예를 들어 `2-L-1-3` 주문은 왼쪽 3단 명패를 읽고 마스트의 흡착 패드를 상자 높이에 맞춘다. 로봇은 재고 DB에서 지정 품목의 섹터와 칸을 찾아간다. 선반 명패를 읽은 뒤 패드 옆 카메라로 상자의 품목 라벨을 확인한다. R1이 빈 롤테이너를 P-01에 가져오면 두 로봇이 주문에 맞는 상자를 그 위에 쌓는다. 주문 수량을 모두 채우면 양쪽 앞문이 닫혀 잠긴 뒤 R1이 출고장으로 운반한다. 다른 품목이면 그 칸을 오배치로 기록하고 대기 중인 다른 품목을 먼저 집는다. 동료 로봇은 진행 중인 운반을 계속한다. 같은 통로와 공용 교차로에서는 먼저 진입한 로봇이 나올 때까지 다음 로봇이 기다린다. [두 로봇 시연 영상](docs/media/fleet-picking.mp4)

```sh
python twin/sector_stock.py --db warehouse.sqlite3 init --demo
python twin/run_warehouse.py --stock-db warehouse.sqlite3 --pick-orders examples/shipping-orders.json --ship-date 2027-03-03 --viewer
python twin/sector_stock.py --db warehouse.sqlite3 history --sector 1-R-1-1
```

두 로봇의 팔과 승강축 이동 범위를 점선으로 보려면 두 번째 명령 끝에 `--show-reach`를 붙인다. 재고를 바꾸지 않고 한 대만 시험하려면 `python twin/robot_probe.py --robot R1 --sector 1-R-2-3 --mass-kg 0.300 --viewer`를 실행한다. [점선 예시와 로봇별 적재 시험](docs/FLEET.md#robot-reach)

첫 명령은 예제 상자 6개를 한 번 입고한다. 두 로봇 모드에서 `--ship-date`를 생략하면 새 주문을 먼저 처리하고, SQLite에 기록한 후순위 주문의 부족분만 다시 찾는다. `python twin/sector_stock.py --db warehouse.sqlite3 deferred`로 품목별 주문·적재·미피킹 수량을 확인할 수 있다. 3월 3일 출고 후 같은 DB로 3월 4일 주문을 실행하면 남은 2개를 사용한다. 각 섹터에 무엇을 넣었고 어느 로봇이 가져갔는지 이력에서 확인할 수 있다. [입고·이동·출고 실습](docs/FLEET.md) · [재고와 섹터 이력 예시](docs/media/sector-stock.html) · [날짜별 주문표](docs/shipping-orders.html)

두 로봇은 잔량이 25% 이하가 되면 맡은 운반을 마친 뒤 각자의 충전소로 간다. 한 대가 충전하는 동안 다른 한 대는 피킹을 계속한다. 위 출고 명령에 `--battery-start 82 20`을 추가하면 R2의 자동 충전을 볼 수 있다. [충전소와 배터리 잔량 설정](docs/FLEET.md#로봇-배터리와-자동-충전)

주문표에 A 또는 B 목적지를 지정하면 해당 롤테이너를 반입한다. 로봇은 상자를 내릴 때와 그립을 풀 때 카트 QR을 읽으며, 판독 실패나 목적지 불일치 시 상자를 잡은 채 멈춘다. [A·B행 주문과 오배송 검증](docs/FLEET.md#a행과-b행-롤테이너)

[출고 주문표](docs/shipping-orders.html)에서 카트당 허용 하중을 kg으로 입력하면 예상 대수와 카트별 적재량을 확인할 수 있다. 예를 들어 0.400 kg 한도에서 부품 한 개와 소모품 두 개는 0.400 kg과 0.160 kg 두 대로 나뉜다. [kg 한도 설정과 결과 읽기](docs/FLEET.md)

### 한 대로 팔레트 적재 연습하기

날짜별 출고 주문표에서 실행 방식을 **한 로봇 · 예제 재고**로 고르고 출고일과 두 품목의 수량을 입력한다. 주문표를 JSON으로 저장해 저장소 루트에 두고 화면에 나온 명령을 실행한다. 저장소의 예제 주문표는 아래 명령으로 바로 실습할 수 있다. [날짜별 출고 주문표](docs/shipping-orders.html) · [단일 팔레트 예제 JSON](examples/pallet-orders.json) · [운반과 2단 적재 영상 · 27초](docs/media/pallet-order.mp4)

```sh
python twin/run_warehouse.py --pick-orders examples/pallet-orders.json --ship-date 2027-03-03 --viewer
python twin/run_warehouse.py --pick-orders examples/pallet-orders.json --ship-date 2027-03-04 --viewer
```

| 출고일 | A4-01 부품 상자 | A4-02 소모품 상자 | 팔레트 P-01 |
|---|---:|---:|---|
| 3월 3일 | 2개 | 2개 | 아래에 부품 2개, 각 상자 위에 소모품 1개씩 |
| 3월 4일 | 1개 | 1개 | 두 상자를 1단에 나란히 적재 |

출고일마다 새 시뮬레이션을 시작한다. 두 보관 위치에 각각 3개를 두고 4번 통로 동쪽 끝의 같은 팔레트에 최대 6개(3열 × 2단)를 적재한다. 날짜가 같은 주문 행은 품목별로 합산한다. 두 로봇의 롤테이너는 문 안쪽부터 최대 32개(4열 × 4줄 × 2단)를 담는다. 밑면 16 × 13 cm인 규격 상자의 가장자리 사이에 2 cm의 목표 여유를 둔다. [수량별 배치와 보관 카트 재개](docs/FLEET.md#표준-상자-밀집-적재)

로봇은 궤도로 보관 위치까지 이동한다. 왼쪽 손목의 패드가 지정 상자에 접촉하면 시뮬레이션의 가상 흡착 결합을 켜고, 리프트로 들어 운반한다. 목표 칸에서 팔레트 또는 아래 상자가 무게를 받으면 결합을 해제한다. 상자가 목표 위치에서 0.5초간 안정돼야 `verified` 한 개로 기록한다. 마지막에는 모든 상자의 지지 관계, 팔레트 하중, 출발지의 잔여 재고를 다시 검사한다. 3월 3일 예제의 화물 질량은 0.80 kg, 최종 팔레트 지지력은 7.848 N이다.

`--viewer`를 빼면 같은 물리를 실행하고 표준 출력에 JSON Lines를 남긴다. 마지막 행의 `requested`, `loaded`, `remaining_stock`, `pallet_load_n`을 읽으면 주문 수량과 실적을 비교할 수 있다. 예를 들어 3월 3일 주문에 `--timeout 10`을 붙이면 첫 상자를 든 상태에서 중단되며 적재 수량은 0이다.

### 새 물건을 선반에 올리기

사진으로 시작하려면 [사진으로 화물 만들기](docs/photo-cargo.html)를 브라우저에서 연다. 정면 사진과 실제 높이를 넣으면 폭을 계산한다. 깊이는 옆면 사진이나 실측값으로 정하고, 한 장만 있을 때는 폭과 같다고 가정할 수도 있다. 미리보기에서 윤곽을 확인하고 저장한 `photo-cargo.xml`을 `--cargo-model`로 불러온다. [촬영 방법과 종이팩 실습](docs/CARGO_LAB.md#사진으로-시작하기)

상자·구·원통은 MJCF `.xml` 하나로 정의한다. CAD 외형은 XML에서 `.obj` 또는 바이너리 `.stl`을 참조한다. 4통로에서 `--cargo-model`로 화물 한 개를 교체해 치수와 하중을 측정할 수 있다. [한국어 실습과 결과 확인](docs/CARGO_LAB.md) · [상자 예제](examples/cargo/parcel.xml) · [종이팩 예제](examples/cargo/carton.xml)

```sh
python twin/run_warehouse.py --four-aisles --rack-height-m 2.5 --cargo-model examples/cargo/parcel.xml --replay-html parcel.html
```

### 10 m 통로 네 개를 주행하며 상체 높이 바꾸기

```sh
python twin/run_warehouse.py --four-aisles --viewer
python twin/run_warehouse.py --four-aisles --rack-height-m 2.5 --viewer
python twin/run_warehouse.py --four-aisles --aisle-heights-cm 8 12 18 22 --viewer
```

두 층 선반 다섯 줄 사이로 통로 네 개가 나 있다. 로봇은 각 통로의 5 m 지점에서 멈춰 상체를 올렸다 내리고, 출구를 지나 옆 통로로 들어간다. 양 끝 표시선 사이가 각각 10 m이므로 네 통로의 직선 구간은 합계 40 m다. 연결로와 회전 공간은 별도다. [창고 전경과 승강 비교](docs/media/four-aisles.jpg) · [연속 주행 영상 · 48초](docs/media/four-aisles.mp4)

선반 높이는 통로 바닥에서 상판 윗면까지 잰다. 기본값은 0.92 m이고 상한은 2.5 m다. `--rack-height-m`는 선반 다섯 줄에 공통으로 적용된다. 상판 위에는 화물을 놓을 수 있다. 영상에서는 가운데 선반(2.50 m)에 높이 30 cm인 청록색 상자를 올려 화물 꼭대기가 바닥에서 약 2.80 m에 있다. 나머지 네 줄의 상판은 비어 있다.

기본 리프트 목표 변위는 순서대로 10, 15, 20, 25 cm다. `--aisle-heights-cm`으로 각 통로에 0~25 cm를 지정할 수 있다. 뷰어는 승강할 때 로봇을 확대한다. `--viewer`를 빼면 같은 물리를 화면 없이 실행하며, JSON에서 통로 번호(`lane`), 통로 내 거리(`lane_progress_m`), 리프트 목표와 센서값(`lift_target_m`, `lift_m`), 완주한 통로 수(`completed_lanes`)를 확인할 수 있다.

### 상자를 떨어뜨리고 정차 기록 재생하기

```sh
python twin/run_warehouse.py --four-aisles --rack-height-m 2.5 --cargo-layout fall --replay-html patrol.html
```

첫 번째 선반 끝을 상자의 무게중심이 6 cm 넘어가도록 놓는다. 상자가 중력으로 통로에 떨어지면 로봇은 전방 두 높이에서 잰 거리(차체 높이 3개, 하단 13개)와 주행 속도에 따라 감속한다. 2.5 m 선반 실험에서 감속 직전 가장 가까운 센서값은 43.1 cm, 정차 판정 시점은 5.52초, 그때의 센서값은 30.7 cm였다. `obstacle_stop`과 종료 코드 1은 순회가 중단됐다는 뜻이다. [낙하와 정차 영상](docs/media/obstacle-stop.mp4)

| `--cargo-layout` | 초기 배치 | 재생 기록에서 볼 점 |
|---|---|---|
| `centered` (기본) | 가운데 상판에 상자 한 개 | 3번 선반 지지력과 가장자리 여유 |
| `overhang` | 같은 상판에서 상자가 약 5 cm 돌출 | 무게를 지탱해도 가장자리 여유는 음수가 된다 |
| `fall` | 1번 선반 끝에 불안정하게 배치 | 상판 접촉 상실, 바닥 접촉, 로봇 감속 순서 |
| `floor` | 1번 통로 바닥에 미리 배치 | 같은 주행 조건에서 낙하 과정 없이 장애물 앞 정차 |
| `empty` | 모든 상판을 비움 | 빈 선반 상태로 네 통로 완주 |

`patrol.html`을 브라우저로 열면 이동 궤적, 리프트, 화물 상태, 접촉 하중과 전방 거리를 시각별로 볼 수 있다. 재생 속도를 바꾸거나 주요 동작으로 바로 이동할 수 있다. **JSONL 열기**로 다른 4통로 실행 기록도 읽을 수 있다. 예제 HTML은 내려받아 열면 설치나 네트워크 연결 없이 작동한다. [정상 완주 재생](docs/media/patrol-complete.html) · [낙하·정차 재생](docs/media/patrol-stop.html) · [화면 미리보기](docs/media/patrol-replay.jpg)

### 구를 양손으로 들어 궤도로 운반하기

```sh
python twin/run_warehouse.py --carry-sphere --viewer
```

로봇이 작업대 옆 바닥의 구(반지름 25 cm, 1 kg)로 접근한다. 두 손가락 끝에서 각각 접촉력이 측정되면 그 지점에 손당 최대 18 N인 가상 스프링을 건다. 상체 리프트로 구를 들어 올려 바닥과 10 cm 이상 떨어진 상태를 1초 유지한 뒤, 좌우 궤도를 반대로 돌려 선회하고 앞으로 1 m 운반한다. 주행은 좌우 네 개씩 배치한 로드휠이 담당한다. [실제 구 운반 시연 · 27초 MP4](docs/media/sphere-carry.mp4)

기본 배치에서 구를 든 채 24.5° 선회했다. 선회를 마친 뒤부터 정차까지 베이스와 구가 각각 1.004 m, 1.002 m 전진했다. 선회·주행·정차 중 구 밑면과 바닥 사이의 최소 거리는 16.9 cm였고 같은 구간에서 차체의 최대 기울기는 3.0°였다. 손끝 접촉과 바닥 간격은 시뮬레이션 시간 2 ms마다 검사한다. 정차 후에도 양손으로 1초간 지지하면 `sphere_stop` 단계에서 `passed`를 출력한다.

### 빵 트레이에 상자 내려놓기

```sh
python twin/run_warehouse.py --to-tray --viewer
```

빈 트레이는 30 × 20 cm, 질량은 300 g이다. 두께 6 mm의 바닥판과 높이 24 mm의 네 테두리를 각각 충돌 형상으로 만들었다. 기본 장면에서는 여섯 번째 물체로 작업대 위에 놓인다. 이송 시연에서는 시작할 때 빈 트레이를 목적지 선반에 놓는다.

작업대 옆 바닥에는 일곱 번째 물체인 청록색 구가 있다. 반지름 25 cm(지름 50 cm), 시뮬레이션 질량 1 kg이며, 힘을 받으면 바닥에서 자유롭게 구른다. [구가 있는 전체 장면](docs/media/warehouse-sphere.jpg)

![선반 위의 빈 빵 트레이와 손을 회수한 뒤 상자를 받치고 있는 같은 트레이](docs/media/bread-tray.jpg)

검지가 상자를 실제로 0.5초 누르면 손목과 상자 사이에 가상 스프링을 건다. 상자 밑면이 작업대에서 5 cm 이상 떨어진 채 1초를 유지해야 출발한다. 선반에 도착하면 상자 모서리가 테두리 안에 들어오는지 확인하고 보조력을 끈다. 손을 회수한 뒤 트레이 바닥이 상자 무게를 1초간 안정적으로 받으면 성공이다. 기본 배치의 완료 시각은 28.59초, 트레이 위 상자는 0.250 kg, 트레이까지 합친 선반 하중은 0.550 kg이다. 새 로그의 `tray_load_kg`과 `shelf_load_kg`에서 확인할 수 있다. 화면과 JSON의 `Spring ON/OFF`, `assist_active`가 보조 여부를 나타낸다.

### 위치를 바꾸어 접촉 비교하기

```sh
python twin/run_warehouse.py --compare
python twin/run_warehouse.py --box-offset-cm 2 --viewer
python twin/run_warehouse.py --box-offset-cm 2 --adaptive --viewer
```

같은 작업대에서 상자를 안쪽으로 0, 1, 2 cm 옮긴다. 고정 자세는 앞의 두 위치에서 통과하고 2 cm에서 시간 초과된다. `--adaptive`는 접근 직전에 시뮬레이터에서 읽은 상자 자세를 바탕으로 왼팔 7개 관절의 목표를 계산한다. 세 위치 모두 0.5초 접촉을 통과한다. 비교 표는 표준 오류로, 위치별 JSON 한 줄은 표준 출력으로 나온다. `--to-tray --adaptive --box-offset-cm 2`로 보정된 위치에서 이송까지 실행할 수 있다.

### 주행과 승강만 연습하기

```sh
python twin/run_warehouse.py             # 작업대 접근 → 정차 → 18 cm 승강 지령 → 복귀
python twin/run_warehouse.py --viewer    # 같은 시나리오를 3D 창에서 보기
python twin/run_warehouse.py --touch-box # 승강 후 왼손 검지로 상자에 닿았다가 팔을 회수
```

작업대 앞 3 cm 이내에서 방향 오차 3° 이내, 수평 속도 2 cm/s 미만, 회전 속도 2°/s 미만을 0.5초 유지하면 리프트가 올라간다. JSON에는 방향 오차(`heading_error_rad`)와 회전 속도(`base_angular_speed_rad_s`)를 각각 rad, rad/s로 기록한다. 기본 시연은 `lower`, 이송 시연은 `release` 단계의 `passed`에서 끝난다.

`--touch-box`에서는 검지와 상자 사이의 접촉 여부, 접촉력(`index_box_force_n`), 연속 접촉 시간(`index_box_contact_s`)도 기록한다. 접촉력이 0보다 큰 상태를 0.5초 유지해야 통과한다. `--touch-box --timeout 11.48`로 실행하면 마지막 줄에서 접촉은 있었지만 0.49초에서 시간이 끝난 경우를 볼 수 있다.

`--timeout 2`로 제한 시간을 줄이면 마지막 단계와 `timeout`을 출력하고 종료 코드 1을 반환한다. 승강 중 정차 범위를 벗어나면 `lost_parking_position`, 시뮬레이션 경고나 유효하지 않은 센서값을 감지하면 `simulation_error`와 원인을 출력한다.

`--to-tray --timeout 18`은 이송 중 실패를 재현한다. 18초 시점에 상자가 트레이 중심에서 23.38 cm 떨어져 있고 베이스가 움직여서 `unmet_conditions`에 `tray_center`와 `base_speed`가 기록된다. 이송 중 로봇이 작업대나 선반에 닿으면 `furniture_contact`에 접촉한 물체 이름을, 보조 스프링이 4 cm 이상 늘어나면 `lost_assisted_grip`에 이격 거리를 기록한다.

```sh
python -m unittest discover -s tests -v   # 한글 경로, 배치, 주행·승강·접촉, 실패 경로 검증
python twin/build_scene.py               # G1 전체 장면 컴파일
python twin/render_check.py 2.0 out.png   # 정지 장면 PNG
python twin/hand_check.py hand           # 왼손을 펴고 쥔 모습 PNG 2장
python twin/run_twin.py --seconds 1       # G1 에셋 없이 실행 가능한 2관절 팔 예제
python twin/run_twin.py --viewer --seconds 2  # 2초간 시뮬레이션 후 창 자동 종료
```

### 같은 영상을 다시 만들기

```sh
python -m pip install "Pillow>=10.1" imageio-ffmpeg==0.6.0
python twin/record_demo.py docs/media/bread-tray-transfer.mp4
python twin/record_demo.py --carry-sphere docs/media/sphere-carry.mp4
python twin/record_demo.py --four-aisles --rack-height-m 2.5 docs/media/four-aisles.mp4
python twin/record_demo.py --four-aisles --rack-height-m 2.5 --cargo-layout fall docs/media/obstacle-stop.mp4
python twin/build_demo_video.py
```

녹화 전용 패키지는 위 명령에만 필요하다. 영상은 1280 × 720, 24 fps이며 영문 설명과 실측값을 담는다. 4통로 영상은 이동을 5배속, 승강을 1배속으로 재생한다. 트레이 영상은 마지막에 상자 위치를 2 cm 바꾸는 비교 실험을, 구 운반 영상은 정차 후 최소 바닥 간격과 운반 거리를 보여 준다. [개선점과 확장 순서, 실험 기록](docs/STAGES.md)

