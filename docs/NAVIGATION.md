# 출고 복구와 두 로봇 주행 실험

[기본 준비](../README.md#준비)를 마친 뒤 저장소 루트에서 실행한다. 추가 모델 다운로드나 LLM 호출은 없다. 아래 수치는 Windows, MuJoCo 3.17.0에서 조건별로 한 번씩 측정한 모의 시간과 위치다. 실물 로봇의 정격이나 현장 성공률은 알 수 없다.

## 1차 · 정렬 실패와 출고 기록

기본 배차를 유지하고 1번과 5번 물건을 바꾼다. 재현할 때는 새 DB 이름을 쓴다.

```powershell
python.exe twin/sector_stock.py --db recovery.sqlite3 init --demo
python.exe twin/run_warehouse.py --stock-db recovery.sqlite3 --pick-orders examples/shipping-orders.json --ship-date 2027-03-03 --swap-units 1 5
python.exe twin/sector_stock.py --db recovery.sqlite3 attempts
python.exe twin/sector_stock.py --db recovery.sqlite3 report --output recovery.html
```

- 잘못 놓인 물건을 발견한 칸은 보류한다. 같은 품목의 대체품을 찾아 4개를 싣고 A행 카트를 출고장에 놓는다. 재실행하면 `already_dispatched`가 나오고 운행 시도와 출고 이력은 늘지 않는다.
- 윗상자를 내릴 때 아래 상자의 실제 위치를 기준으로 깊이를 한 번 보정한다. 지지면과 간격이 10mm 넘게 남아 있을 때 최대 25mm만 조절한다. MuJoCo 좌표를 사용하므로 실제 장비에는 위치 측정이 필요하다. 최초 목표와 QR 검증을 유지하며 지지력과 위치 오차 23mm 미만 조건을 함께 확인한다.
- 재시험은 550.34초에 끝났고 로봇 간 접촉은 0건이었다. 최종 위치 오차는 1.92~16.21mm, 측정 하중은 0.800000kg이었다. 같은 주문을 다시 실행한 뒤에도 운행 시도는 1건, 출고 이력은 4건, 오배치 기록은 1건이었다. 기존 실패 사례는 [이전 검증 기록](STAGES.md#mismatch-reproduction)에 남겼다.
- SQLite 버전 13에 `dispatch_attempts`를 추가했다. 시뮬레이터가 반환한 중단 사유, 카트 번호, 미확정 품목과 수량, 측정 하중, 로봇별 마지막 방향과 속도를 확인할 수 있다. 중단된 시도에서 이미 안착했다고 관측한 물건도 출고가 확정될 때까지 장부에 남는다. 영수증 검증에서 예외가 나면 트랜잭션 전체를 되돌린다.
- 재고표의 측정량과 한도를 kg 소수 여섯 자리로 표시한다. 주문 배정 때 한도를 초과할 수 없다. 시뮬레이터의 접촉력으로 환산한 측정량에만 0.0005kg 허용 오차를 적용한다.

### 등록 범위 밖 부하 시험

```powershell
python.exe twin/robot_probe.py --robot R1 --sector 4-R-2-3 --mass-kg 1.5 --timeout 175
python.exe twin/robot_probe.py --robot R2 --sector 1-R-2-3 --mass-kg 1.5 --timeout 175
```

카트 앞 접근·회전·재정렬 단계에서 7초가 지나도 준비되지 않으면 좌우 잔차까지 반영해 다시 정렬한다. 직선 구간은 목표 부근에서 정지하고 마지막 회전은 작은 각도 명령을 허용한다. 속도와 각속도가 안정돼야 다음 단계로 간다. 정렬 단계별 30초, 최종 도킹 20초, 카트 견인 전 접근 30초를 넘기면 해당 실패 사유를 반환한다.

| 로봇과 선반 | 재정렬 횟수 | 적재 시각 | 안착 오차 |
|---|---:|---:|---:|
| R1 · 4-R-2-3 | 2 | 119.84초 | 12.09mm |
| R2 · 1-R-2-3 | 1 | 120.51초 | 11.42mm |

두 사례는 첫 칸에서 상자를 들어 P-01에 내려놓을 때까지만 측정했다. 일반 재고 등록 범위는 0.08~0.30kg이다.

## 2차 · 장면과 평가

[Blender 변환기](REAL2SIM.md)의 `--split`은 복원한 랙에서 앞뒤 기둥과 가로 보를 높이별로 분리한다. 부품 외형의 간격은 `part_clearance`에서 읽는다. 벤치마크는 시작부터 물체가 겹친 장면을 무효로 분리하고 실제 주행 중 충돌은 0점으로 남긴다. 실행별 입력 장면의 해시와 보고서를 함께 보관한다.

## 3차 · 창고의 우회와 교차로 재계획

```powershell
python.exe twin/robot_probe.py --robot R1 --scene examples/real2sim/conveyor.json --avoid-fixtures
python.exe twin/robot_probe.py --robot R1 --scene examples/real2sim/staged-pallet.json --avoid-fixtures
```

첫 명령에서는 R1이 고가 컨베이어 아래로 지나간다. 두 번째 명령에서는 임시 적치된 팔레트를 돌아간다. `transits`의 `height_m`과 `blocked_by`에 주행 높이와 직선 경로를 가로막은 물체 이름이 남는다. [랙과 주차 장비를 포함한 장면별 결과](REAL2SIM.md#창고-통로-예제)를 함께 확인할 수 있다.

`robot_benchmark.py`와 `run_warehouse.py --stock-db … --pick-orders …`에도 `--scene`과 `--avoid-fixtures`를 함께 쓸 수 있다. 다음은 카트 반입부터 출고장 이송과 복귀까지 확인하는 단일 주문이다.

```powershell
python.exe twin/sector_stock.py --db detour.sqlite3 init --demo
python.exe twin/run_warehouse.py --stock-db detour.sqlite3 --pick-orders examples/real2sim/one-order.json --ship-date 2027-03-03 --scene examples/real2sim/staged-pallet.json --avoid-fixtures --timeout 330
python.exe twin/sector_stock.py --db detour.sqlite3 attempts
```

기본 재고의 PARTS 1개를 312.13초에 출고했다. 출발과 복귀 시 각각 우회한 좌표가 `detours`에 남았다. 로봇 간 접촉은 0건이었고 최종 적재 오차는 10.97mm였다. 주문을 다시 실행했을 때 `already_dispatched`를 반환했고 출고 기록과 운행 시도는 각각 1건이었다.

**적용 구간**  창고는 기존 통로 예약을 유지한다. 두 로봇의 대기 위치와 동쪽 교차로 사이에서만 추가 고정물을 피한다. 0.25m 격자에서 회전된 고정물 경계를 각 방향으로 0.85m 확장하고 A*로 찾은 경로의 직선 구간을 검사한다. 복귀 마지막에는 견인을 위해 차체 방향을 맞춘다. 경로가 없으면 `no_route`로 중단한다. 선반 안쪽, 도킹, 견인 경로는 기존 경로를 따르며 고정물과 접촉하면 중단한다.

### 교차로에서 제어기 비교

```powershell
python.exe twin/drive_model.py
python.exe twin/navigation_lab.py --controller mpc --output real2sim-local/nominal.json
python.exe twin/navigation_lab.py --model real2sim-local/drive/model.json --svg real2sim-local/routes.svg
```

기본 코스는 같은 창고의 궤도 로봇 두 대를 평지에 올린 별도 주행 실험이다. 피킹과 견인, 재고 변경은 없다. R1은 서쪽에서 동쪽, R2는 남쪽에서 북쪽으로 각각 7m 떨어진 목표를 향해 움직인다. 1.2초에 고정물이 하나 더 나타나면 현재 위치에서 두 경로를 다시 계산한다. 장애물 위치와 등장 시각은 시뮬레이터가 제공한다. `--scene`으로 바닥부터 높이 2m 구간에 걸치는 추가 고정물의 수평 투영을 넣을 수 있다.

R1의 남은 경로를 우선 예약한다. R2가 앞으로 0.5m 진행했을 때 그 경로와의 거리가 1.6m 미만이면 양보한다. 중심 간 거리가 1.2m 미만이거나 물리 접촉이 발생하면 시험을 중단한다. 고정 우선순위라서 서로 길을 막는 모든 상황의 교착 해소를 보장하지 않는다. 두 로봇이 목표 반경 0.10m 안에 들고 전진 속도와 회전 속도가 안정돼야 완주로 기록한다.

![세 제어기의 경로와 시간에 따른 중심 간 거리](media/navigation-comparison.svg)

| 제어기 | 완주 | 경로 오차 RMSE | 두 로봇 최소 중심 거리 | R2 양보 |
|---|---:|---:|---:|---:|
| PID | 22.65초 | 76.9mm | 1.812m | 10.25초 |
| Pure Pursuit | 23.15초 | 104.4mm | 1.797m | 10.75초 |
| MPC 기본 모델 | 22.45초 | 203.5mm | 1.578m | 10.15초 |
| MPC 보정 모델 | 22.90초 | 125.8mm | 1.814m | 10.35초 |

이 코스에서는 PID의 경로 오차가 가장 작았다. MPC는 보정 후 기본 모델보다 오차가 38.2% 줄고 완주 시간이 0.45초 늘었다. 경로 오차는 주행 명령을 내린 두 로봇의 위치와 해당 경로 구간 사이 거리의 제곱평균제곱근이다. 목표 정차와 양보 중인 표본은 제외한다. 제어 주기는 0.05초이며 그림은 0.2초 단위로 저장한 좌표를 사용한다.

PID는 전방 목표점의 방향 오차를 제어하고 Pure Pursuit는 전방 0.5m 지점까지의 곡률로 조향한다. MPC는 전진 속도 5개와 회전 속도 17개의 조합을 0.8초간 예측하고 첫 제어 주기만 실행한 뒤 다시 계산한다. `real2sim-local/navigation.json`의 `events`에 최초·변경 경로, `trace`에 위치와 양보 여부가 남는다.

## 물리 모델 보정

`drive_model.py`는 무부하 로봇의 직진과 회전 명령을 바꾸며 응답을 측정한다. 명령의 불감대와 정상상태 이득, 1차 지연 시정수를 각각 추정한다. 앞 192개 구간으로 맞추고 마지막 96개 구간에서 첫 측정값만 주어 연속 예측한다. 기본 모델은 명령한 속도에 즉시 도달한다고 본다.

| 측정값 | 보정 전 RMSE | 보정 후 RMSE | 이득 | 시정수 |
|---|---:|---:|---:|---:|
| 전진 속도 | 0.04928 m/s | 0.04469 m/s | 1.0230 | 55.4ms |
| 회전 속도 | 0.36900 rad/s | 0.15821 rad/s | 0.4182 | 15.0ms |

이 계수는 MPC 내부 예측에만 쓴다. MuJoCo의 질량, 마찰계수, 접촉 판정은 유지한다. 여기서 검증한 로그는 MuJoCo에서 측정했다. 실물에서는 하중과 바닥이 달라질 수 있으므로 별도 측정과 검증이 필요하다.

```powershell
python.exe twin/drive_model.py --csv real2sim-local/drive/response.csv --output real2sim-local/refit
python.exe twin/navigation_lab.py --controller mpc --model real2sim-local/refit/model.json
```

외부 CSV의 열 순서는 `t_s,cmd_m_s,cmd_rad_s,speed_m_s,yaw_rad_s`다. 각 행은 현재 시각, 다음 표본까지 적용할 전진·회전 명령, 현재 차체 전방 속도·요 각속도다. 일정한 시간 간격으로 최소 31행을 준비하고 앞쪽 2/3 구간에 두 명령의 변화를 모두 포함한다. 외부 로그에서도 검증 구간의 오차가 줄었는지 확인한 뒤 모델을 선택한다.

## 자동 검사

테스트용 임시 DB를 쓴다. `LONG_FLEET_TESTS`를 지정하면 오배치 출고와 중복 실행, 고부하 적재, 우회 적재도 검사한다. [Blender 변환 환경](REAL2SIM.md)을 준비했다면 `BLENDER_PYTHON`을 해당 Python 실행 파일로 지정한다.

```powershell
$env:LONG_FLEET_TESTS = "1"
python.exe -m unittest discover -s tests -p test_recovery.py -v
python.exe -m unittest discover -s tests -p test_navigation.py -v
python.exe -m unittest discover -s tests -p test_real2sim.py -v
```
