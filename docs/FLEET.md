# 두 로봇으로 날짜별 주문 출고하기

R1이 빈 롤테이너를 적재장 P-01로 가져오면 두 로봇이 선반 명패와 상자 품목을 읽고 카트에 주문을 쌓는다. 주문 수량이 채워지면 R1이 적재 카트를 출고장에 인계한다. 시연 영상에서 카트 연결, 상자 판독, 적재 상태와 반출을 차례로 볼 수 있다. [시연 영상](media/fleet-picking.mp4) · [3월 3일 출고 직후의 재고표](media/sector-stock.html)

## 주문표와 배차 실험

[출고 주문표](shipping-orders.html)는 빈 상태에서 시작한다. 날짜와 목적지를 고른 뒤 수량을 입력해 저장한다. 여러 날짜를 입력하면 한 파일에 함께 저장된다. ‘예제 주문 불러오기’는 없는 날짜·목적지 조합만 추가한다. 단일 로봇 주문과 두 로봇 주문은 따로 편집한다.

기본 배차는 기존 작업 순서(`queue`)를 따른다. 두 로봇 실행 명령에 `--dispatch-policy nearest`를 붙이면 대기 지점에서 교차로와 통로 입구를 거쳐 선반까지 가는 거리가 짧은 적재 가능 작업부터 고른다. 같은 초기 조건에서 두 방식을 다시 측정하려면 아래 명령을 실행한다. 서로 독립된 DB 복사본을 만들고 출고와 보관·복구 시나리오까지 실행해 한 파일에 기록한다.

```powershell
python twin/dispatch_lab.py dispatch-lab.html
```

카트 적재가 거부되면 `python twin/sector_stock.py --db warehouse.sqlite3 refusals`로 조회한다. `expected_cart_id`는 주문에 배정한 카트, `scanned_cart`는 마지막 QR 판독값이다. 같은 A행이어도 A-01과 A-02를 구분한다. 예전 DB는 열 때 갱신하며 과거에 저장되지 않은 기대 번호는 ‘기록 없음’으로 표시한다.

<a id="robot-reach"></a>

## 로봇별 구동 범위와 한 상자 적재 시험

**점선**은 차체를 현재 위치와 방향에 고정했을 때 도구 끝의 기준점이 움직일 수 있는 평면이다. R1은 청록색, R2는 노란색이다. 점은 현재 끝점, `Z`는 바닥에서 끝점까지의 높이다. 팔은 1.10 m, 승강축은 2.10 m 이동한다. 승강축의 이동량과 바닥에서 잰 높이는 기준점이 다르다. 차체가 이동하거나 회전하면 점선도 따라 움직인다.

![두 로봇의 도구 끝 이동 범위와 현재 높이](media/fleet-reach.png)

그림은 두 범위를 비교하기 위해 자세를 정해 렌더링한 예시다. 점선은 선반이나 다른 로봇과의 간섭, 물건 크기·무게, 그립 방식까지 반영한 작업 가능 영역은 아니다. 도구의 기준점은 흡착 패드 중앙이다. 원통 집게가 벌어지거나 내려가는 부분까지 포함하지 않는다.

**한 대씩 시험하기**  빈 카트가 P-01에 있고 선택한 로봇만 물건을 집는다. 다른 로봇도 장면에 남아 있다. 창고 DB가 필요 없고 재고도 변경하지 않는다.

```powershell
python twin/robot_probe.py --robot R1 --sector 1-R-2-3 --mass-kg 0.300 --viewer
python twin/robot_probe.py --robot both --sector 1-R-2-3 --mass-kg 0.240 0.300
python twin/robot_probe.py --robot R2 --sector 1-R-2-3 --mass-kg 0.300 --battery 25
```

`both`는 매번 같은 선반 첫 칸과 새 장면에서 R1과 R2를 각각 시험한다. `--viewer`를 켜면 시험 중인 로봇의 점선이 보인다. 상자는 160 × 130 × 60 mm 규격으로 고정하고 질량만 바꾼다. `--mass-kg`은 이 상자 하나의 시험 질량이다. 사용자 상자 등록 범위 0.080~0.300 kg 밖의 값은 모의 부하 시험으로 표시한다. 실제 기계의 정격하중은 이 시험에서 구할 수 없다.

결과는 시험당 JSON 한 줄이다. `placed`는 물건을 놓고 그립을 해제해 정착을 확인했다는 뜻이다. 그 순간에 시험을 종료하며 카트 견인과 출고장 검사는 포함하지 않는다. 기본 제한은 시험당 모의 270초이고 `--timeout`으로 바꿀 수 있다. 전체 시험이 성공할 때만 종료 코드 0을 반환한다. [로봇별 결과와 한계](STAGES.md#robot-capacity)

| 결과 필드 | 읽는 방법 |
|---|---|
| `lifted_at_s` | 상자를 들어 선반에서 띄운 시각. 들어 올리기 전에 끝나면 `null` |
| `at_cart_s` | 카트 앞 정렬과 첫 목적지 QR 확인을 마치고 하강을 시작한 시각. 그 전에 끝나면 `null` |
| `phase`, `t_s` | 마지막 동작과 시험 시작부터 경과한 모의 시간(초) |
| `base_xy_m`, `tool_z_m` | 종료 시점 차체의 바닥 좌표와 도구 끝 높이(m) |
| `offset_mm` | 적재 성공 시 상자 중심과 목표 위치의 수평 편차(mm) |

**두 로봇 출고 화면에서 보기**  기존 `run_warehouse.py`의 재고 출고 명령에 `--viewer --show-reach`를 붙이면 두 대 모두 표시한다. `--show-reach R1` 또는 `--show-reach R2`를 쓰면 카메라가 선택한 차체를 따라간다. 단독 시험에서도 이 추적 시점을 사용한다. 선반이 점선을 가리면 마우스로 시점을 돌려 볼 수 있다. 표시 대상과 배차는 독립적이다. 이 명령은 실습 DB의 재고와 출고 이력을 갱신한다.

```powershell
python twin/run_warehouse.py --stock-db warehouse.sqlite3 --pick-orders examples/shipping-orders.json --ship-date 2027-03-03 --viewer --show-reach
```

## 허용 하중과 적재량을 kg으로 확인하기

[출고 주문표](shipping-orders.html)에서 **카트당 허용 하중 (kg)**을 입력한다. 카트 자체 무게는 제외한다. 모든 날짜와 목적지에 같은 한도가 적용된다. 비워 두면 기존 수량·치수·적층 조건만 적용한다. 한 로봇 모드에서는 고정 팔레트 한 대에 실을 수 있는 질량을 입력한다.

예를 들어 부품 1개(0.240 kg)와 소모품 2개(각 0.160 kg)를 주문하고 한도를 0.400 kg으로 잡으면 다음과 같이 배정된다. 이 한도는 분할 실습용 예시다.

| 카트 순서 | 화물 | 적재량 | 한도 |
|---|---|---:|---:|
| A행 첫 번째 | 부품 1개와 소모품 1개 | 0.400 kg | 0.400 kg |
| A행 두 번째 | 소모품 1개 | 0.160 kg | 0.400 kg |

주문표를 저장하면 JSON의 최상위에 `max_load_kg`이 들어간다.

```json
{
  "max_load_kg": 0.4,
  "orders": [
    {"ship_date": "2027-03-03", "destination": "A", "items": {"PARTS": 1, "SUPPLIES": 2}}
  ]
}
```

실행할 때 `--max-load-kg 0.4`로도 한도를 지정할 수 있다. 주문표와 명령 양쪽에 값이 있으면 작은 값을 적용한다. 한 품목이 한도를 넘거나 고정 팔레트에 하루 주문을 모두 실을 수 없으면 피킹 전에 거부한다. 이미 나눈 카트는 번호와 내용을 유지한다. 재실행 시 기존 한도를 완화하지 않으며 새 한도가 미완료 카트의 배정량보다 작으면 중단한다.

| 입력 또는 결과 | 의미 |
|---|---|
| `mass_kg` | 등록한 품목 한 개의 질량. 원통 트레이는 내용물까지 합쳐 0.220 kg이다. |
| `top_load_kg` | 해당 상자 위에 쌓을 수 있는 질량. 0이면 위에 쌓지 않는다. |
| `max_load_kg` | 주문을 배정할 때 적용하는 카트 또는 팔레트 한 대의 화물 한도 |
| `planned_load_kg` | 해당 카트에 배정한 전체 화물 질량 |
| `expected_load_kg` | 실제 적재 기록에 포함된 화물의 등록 질량 합계. 재고가 부족할 때는 계획보다 작을 수 있다. |
| `pallet_load_kg` | 모의 적재대가 받는 수직 지지력을 모델의 중력가속도로 나눈 환산값 |

`python twin/sector_stock.py --db warehouse.sqlite3 cart`로 카트별 결과를 읽는다. `python twin/sector_stock.py --db warehouse.sqlite3 report --output stock.html`로 만든 재고표에는 적재량과 한도가 함께 표시된다. 과거 기록에 kg 값이 없으면 ‘기록 없음’으로 표시한다.

배정할 때는 등록 질량을 그대로 비교한다. 견인 직전에는 시뮬레이션으로 계산한 하중을 다시 확인한다. 접촉 계산의 작은 변동을 감안해 0.0005 kg까지만 오차를 허용한다. 재고표에서 측정량과 한도를 소수 여섯 자리로 표시한다. 한도 0.400 kg에 0.430 kg이 감지되면 결과에 `load_limit_exceeded: true`가 표시되고 카트가 정지한다. 실물 장비의 과부하 차단 기능이나 정격하중은 검증하지 않았다. 접촉력과 그리퍼 힘은 진단용으로 N 단위를 유지한다.

## A행과 B행 롤테이너

A행과 B행 카트의 뒤쪽 고정 프레임에 각각 QR 하나를 붙였다. 카메라로 읽으면 `CART:A`, `CART:B`가 나온다. 카트마다 적재 위치가 정해져 있어 R1이 주문 목적지의 빈 카트를 반입한다. 각 로봇은 상자를 내리기 직전과 그립을 풀기 직전에 같은 카트 QR을 읽는다. 반대 목적지이면 `cart_destination_mismatch`, 판독할 수 없으면 `cart_qr_unreadable`로 멈추며 상자를 잡은 상태를 유지한다.

같은 날 두 곳으로 보내려면 주문표에서 날짜는 같게 두고 목적지별로 수량을 입력한다. 두 로봇이 목적지 하나씩 순서대로 작업한다. SQLite는 출고일과 목적지를 함께 사용해 적재 위치, 후순위 수량, 재실행 여부를 구분한다. 출고 이력의 `scanned_cart`가 상자를 놓을 때 읽은 값이다. 이전 주문표에서 목적지를 생략하면 A행으로 처리하며, 기존 출고 이력에는 당시 카트 QR 판독값이 비어 있다.

```json
{"orders": [
  {"ship_date": "2027-03-03", "destination": "A", "items": {"PARTS": 1}},
  {"ship_date": "2027-03-03", "destination": "B", "items": {"SUPPLIES": 1}}
]}
```

위 내용을 `routes.json`으로 저장해서 실행할 수 있다. 오배송 차단을 시연하려면 새 시연 DB에서 첫 출고 명령에 `--dock-cart B`를 붙인다. A행 주문 앞에 B행 카트가 오면 재고와 출고 수량이 유지된다. 같은 날짜에 목적지가 두 곳이면 녹화 명령에 `--destination A` 또는 `--destination B`를 지정한다.

```powershell
python twin/sector_stock.py --db routes.sqlite3 init --demo
python twin/run_warehouse.py --stock-db routes.sqlite3 --pick-orders routes.json --viewer
python twin/sector_stock.py --db routes.sqlite3 history
```

## 로봇 배터리와 자동 충전

R1과 R2는 각자 대기 지점에서 동쪽으로 1 m 떨어진 초록색 충전 패드를 사용한다. 잔량이 25% 이하가 되면 새 상자를 배정받지 않는다. 집은 상자가 있으면 롤테이너에 적재하고, 카트를 견인 중이면 목적지에서 제동과 분리를 마친 뒤 대기 지점을 거쳐 충전소로 간다. 다른 로봇은 열린 롤테이너에 계속 적재할 수 있다. 빈 카트를 가져와야 할 때는 견인을 맡은 R1이 복귀할 때까지 기다린다.

충전은 전용 패드 중심 5 cm 이내에서 정차를 확인한 뒤 시작한다. 뷰어와 녹화 영상에 각 로봇의 잔량이 표시된다. 85%에 도달하면 대기 지점으로 돌아와 다음 작업을 받는다. 충전소 밖에서 완전히 방전되면 시뮬레이션이 `battery_depleted`와 로봇 이름을 기록하고 정지한다.

아래 예시는 새 시연 DB에서 R1을 82%, R2를 20%로 시작한다.

```powershell
python twin/sector_stock.py --db battery-demo.sqlite3 init --demo
python twin/run_warehouse.py --stock-db battery-demo.sqlite3 --pick-orders examples/shipping-orders.json --ship-date 2027-03-03 --battery-start 82 20 --viewer
```

기존 DB는 열 때 자동으로 갱신한다. 잔량 기록이 없는 로봇은 100%로 시작한다. 출고 또는 부분 적재 결과를 확정하면 같은 SQLite 트랜잭션에서 `robot_batteries`에 두 잔량을 저장한다. 다음 주문은 이 값에서 시작한다. `--battery-start`는 이번 실행에서 처음 수행하는 시뮬레이션에만 적용한다. 시간 초과나 중단 후 재시도할 때는 마지막으로 확정된 잔량을 사용한다. 녹화에서도 같은 옵션으로 촬영용 시작 잔량을 지정할 수 있다.

잔량은 시연용 비율 모델로 계산한다. 시뮬레이션 1초당 기본 소모량은 0.003%p이고 주행 1 m당 0.20%p, 카트를 연결하면 0.30%p를 소모한다. 회전과 마스트 승강도 반영한다. 충전 속도는 시뮬레이션 1초당 0.6%p로 설정해 25%에서 85%까지 약 100초가 걸린다. 출고 결과 JSON의 `batteries`에서 로봇별 종료 잔량, 충전 완료 횟수, 소모량과 충전량을 확인할 수 있다.

## 롤테이너 반입과 반출

뒤와 좌우는 높은 철망으로 막고 앞에는 밖으로 열리는 양개문을 달았다. 바닥에서 상단 프레임 중심까지 1.65 m이고, 1.00 × 0.80 m 적재판은 바닥에서 0.18 m 높이다. 네 바퀴는 전용 직선 이송로를 따라 구르고 R1이 후방 견인핀으로 카트를 밀거나 당긴다.

![정면 양개문이 열린 롤테이너와 닫혀 잠긴 롤테이너 비교](media/roll-cage.png)

| 순서 | 카트와 로봇의 동작 | 확인 조건 |
|---|---|---|
| 빈 카트 반입 | R1이 대기장에서 카트를 연결해 P-01까지 2.10 m 밀어 넣는다. | 핀이 맞물린 뒤 대기장 브레이크를 풀고, P-01에서 정차·제동한 뒤 핀을 분리한다. |
| 주문 적재 | P-01에 제동하고 견인핀을 분리하면 양쪽 앞문이 각각 265° 바깥으로 열린다. R1과 R2가 정면에서 문 안쪽 줄부터 최대 4열 × 4줄 × 2단으로 쌓는다. | 앞줄로 넘어가기 전에 뒷줄 적재를 마친다. 윗상자는 아래 상자의 실제 중심에 놓고 지지 접촉과 하중을 확인한다. |
| 적재 카트 반출 | R1이 다시 연결해 출고장까지 3.80 m 끌고 간다. | 이동 중 상자의 쏠림과 지지 상태를 점검한다. 출고장에서 카트를 제동하고 분리한 뒤 마지막 적재 검사를 통과해야 출고가 완료된다. |

로봇이 물러난 뒤 적재장 모터가 양쪽 문을 닫는다. 양쪽 경첩이 닫힌 위치에서 멈추고 잠금장치가 모두 걸려야 견인한다. 문이 걸리거나 견인 중 잠금이 풀리면 작업을 중단한다. 부분 적재면 R1이 문을 잠근 카트를 보관 인계장으로 옮겨 P-01을 비운다. 다음 주문은 새 카트를 쓴다. 재피킹 때는 원래 카트를 P-01로 돌려보내 남은 수량만 채운다. 시뮬레이션은 주문별 보관 카트를 SQLite에 구분해 저장하고 활성 카트 한 대의 인계장 왕복을 재현한다. 문 상태가 없는 과거 기록은 재고표에서 ‘기록 없음’으로 표시한다.

```sh
python twin/sector_stock.py --db tiers-demo.sqlite3 cart --day 2027-03-03
```

`moves`에는 출발·도착 구역, 담당 로봇, 상자 수, 이동 거리, 문 잠금 여부와 도착 시뮬레이션 시간이 남는다. 최종 카트 위치는 `station`, 좌우 문 각도는 `door_angles_deg`, 양쪽 잠금은 `doors_locked`로 확인한다.

## 표준 상자 밀집 적재

부품과 소모품 상자의 밑면은 모두 16 × 13 cm다. 상자 가장자리 사이의 목표 여유는 2 cm다. 고정 팔레트는 폭 방향의 중심 간격이 18 cm다. 롤테이너는 로봇이 문을 향해 돌면서 상자의 긴 변이 깊이 방향을 향하므로 폭 방향 15 cm, 깊이 방향 18 cm로 배치한다. 로봇이 놓은 실제 위치에 따라 간격은 조금 달라진다.

| 장소 | 적재 가능한 표준 상자 | 배치 순서 |
|---|---:|---|
| 고정 팔레트 | 예제 재고 최대 6개 | 접근로에서 먼 쪽부터 최대 3열을 채우고 그 위에 2단으로 쌓는다. |
| 롤테이너 | 카트 한 대당 최대 32개 | 최대 4열, 깊이 4줄, 2단이다. 문 쪽을 비워 둔 채 안쪽 줄부터 채운다. 오른쪽에는 흡착 암이 지나갈 공간을 남긴다. |

![규격 상자 6개와 32개의 목표 배치](media/dense-loading.png)

위 이미지는 현재 배치 좌표로 렌더링한 예시다. 문서 상단의 기존 4개 출고 영상은 간격을 줄이기 전 촬영본이다.

부분 주문은 처음 주문한 전체 수량을 기준으로 자리를 잡는다. 보관 카트를 다시 부르면 SQLite에 기록된 상자의 위치와 회전 방향을 복원하고 남은 자리만 사용한다. 이전 버전에서 이미 상자를 담은 카트는 기존 칸 번호와 간격을 유지한다. [수량별 적재 계획 미리보기](shipping-orders.html)

## 주소 읽는 법

주소는 **라인-좌우-섹터-단** 순서다. **동쪽 팔레트 입구에 서서 서쪽 통로 끝을 바라보는 방향**으로 좌우를 고정한다. 로봇이 돌아서거나 후진해도 주소는 그대로다.

| 통로 | 왼쪽 L | 오른쪽 R |
|---|---|---|
| 1 | 랙 1 | 랙 2 |
| 2 | 랙 2 | 랙 3 |
| 3 | 랙 3 | 랙 4 |
| 4 | 랙 4 | 랙 5 |

예를 들어 `1-R-1-1`과 `2-L-1-1`은 모두 **랙 2**에 있지만 반대 면에 있는 별도의 보관 구역이다. 각 면에는 전용 명패와 재고 칸이 있다. 랙 1과 랙 5는 통로 쪽 한 면만 사용한다. 가운데 랙 3개는 양면을 사용한다. 사용 면 8개에 면당 2개 섹터를 두어 단마다 16개 주소가 있다. 3단을 합치면 주소 48개, 상자 자리 144개다. 선반 구조물의 높이 상한은 2.5 m다.

양쪽 면 모두 서쪽 구역이 섹터 1이고 동쪽 구역이 섹터 2다. 섹터 안의 1~3번 칸은 해당 명패를 정면으로 보고 왼쪽부터 센다. 예를 들어 `2-L-1-1`의 3번 칸은 2번 통로의 왼쪽 랙, 서쪽 섹터, 첫 단에서 명패를 마주 봤을 때 맨 오른쪽 칸이다.

### 단별 높이와 피킹 순서

| 주소 끝자리 | 바닥에서 상자 바닥까지 | 예제 위치 |
|---|---:|---|
| 1단 | 0.18 m | `1-R-1-1` |
| 2단 | 1.10 m | `1-R-2-2` |
| 3단 | 2.00 m | `2-L-1-3` |

선반 높이는 통로 바닥에서 상자가 놓이는 판의 윗면까지 잰다. 3단 명패의 윗부분도 2.5 m 안에 들어간다. 예제 부품 상자는 높이 6 cm이므로 3단에서 집을 때 패드가 닿는 높이는 약 2.06 m다. 랙 높이를 낮추면 해당 높이 안에 선반과 명패가 모두 들어가는 단만 생성한다. 설치할 수 없는 단에 재고가 등록돼 있으면 실행 전에 해당 주소를 안내한다.

카메라는 명패에서 주소를 읽는다. 단별 높이는 랙에 설정된 값을 사용하고, 최종 접근은 시뮬레이터의 마스트 위치, 패드와 상자 사이의 거리, 접촉력으로 확인한다. 주소가 맞더라도 상자가 다른 단에 있으면 수평 암을 뻗기 전에 중단한다.

로봇은 지정 선반 옆에 정차한 뒤 경량 마스트에 달린 카메라를 올린다. 가까운 명패의 **통로·좌우·섹터·단**이 주문 위치와 모두 일치해야 패드가 상자에 접근한다. 2·3단에서는 차체를 정차한 상태로 수평 암을 뻗어 상자 바로 위에서 높이와 위치를 맞추고, 상자가 해당 선반에 지지된 상태에서 패드가 닿아야 흡착한다. 상자를 선반 밖으로 빼낸 뒤 마스트를 운반 높이로 내리고 팔레트로 이동한다. 마스트의 최대 수직 변위는 2.10 m, 수평 암의 최대 변위는 1.10 m다. 상체 자체의 승강 범위는 25 cm다. 로그에서 `shelf_m`은 선반 높이, `tool_m`은 바닥 기준 패드 높이, `lift_m`은 마스트의 변위다.

초기 세 숫자 주소 버전은 모든 재고를 통로 오른쪽에 두었다. 예전 SQLite 파일을 열면 `1-1-1` 같은 주소는 `1-R-1-1`로 바뀐다. 상자 번호, 칸 번호, 이동·출고 이력과 기존 마커 ID를 유지한다. 예전 세 숫자 주소를 명령에 입력해도 같은 오른쪽 면으로 연결된다. 좌우 주소를 이미 쓰던 DB에는 2·3단 주소만 추가되며 기존 물건은 원래 단에 남는다.


## 예제 주문을 이틀 연속 실행하기

[저장소 준비](../README.md#준비)를 마친 뒤 아래 명령을 순서대로 실행한다. 처음 시연할 때는 새 파일 `tiers-demo.sqlite3`에 세 단 예제 재고를 넣는다. `--viewer`를 빼면 같은 시뮬레이션을 창 없이 실행한다.

```sh
python twin/sector_stock.py --db tiers-demo.sqlite3 init --demo
python twin/sector_stock.py --db tiers-demo.sqlite3 list
python twin/run_warehouse.py --stock-db tiers-demo.sqlite3 --pick-orders examples/shipping-orders.json --ship-date 2027-03-03 --viewer
python twin/sector_stock.py --db tiers-demo.sqlite3 report --output stock-after-03.html
python twin/run_warehouse.py --stock-db tiers-demo.sqlite3 --pick-orders examples/shipping-orders.json --ship-date 2027-03-04 --viewer
python twin/sector_stock.py --db tiers-demo.sqlite3 history --sector 1-R-1-1
```

| 시점 | 부품 상자 PARTS | 소모품 상자 SUPPLIES | 팔레트 |
|---|---:|---:|---|
| 예제 입고 직후 | 3개 | 3개 | 비어 있음 |
| 3월 3일 출고 후 | 1개 | 1개 | 부품 2개 위에 소모품 2개 |
| 3월 4일 출고 후 | 0개 | 0개 | 부품 1개와 소모품 1개 |

출고가 끝나면 다음 주문의 카트를 반입하고 같은 DB에 남은 재고를 사용한다. 날짜와 목적지가 같은 완료 주문을 다시 실행하면 기존 결과를 돌려준다. 이미 등록한 주문의 수량을 바꾸면 오류를 표시한다. 가용 수량이 부족하면 정상 재고부터 적재하고 남은 수량을 후순위로 보낸다. 두 로봇 출고의 기본 제한은 4개 이하일 때 시뮬레이션 시간 900초이며, 이번에 집을 수량이 더 많으면 추가 상자당 190초를 더한다. [날짜·목적지별 주문표 작성](shipping-orders.html)

3월 3일 예제 주문은 1번 라인의 오른쪽 1·2단과 2번 라인의 왼쪽 1·3단에서 상자를 가져온다. 3월 4일 주문은 같은 DB에 남은 오른쪽 1·2단 상자를 사용한다.

3월 3일 시연에서 흡착을 확인한 순간 패드 높이는 오른쪽 2단 소모품 상자에서 1.148 m, 왼쪽 3단 부품 상자에서 2.058 m였다. 두 로봇은 상자 4개를 P-01에 적재했다. 최종 팔레트 적재량은 0.800 kg, 로봇 간 접촉은 0회였다.

## 같은 칸에 다른 물건이 있으면 어떻게 될까?

새 예제 DB에서 부품 상자 #1과 소모품 상자 #5의 위치를 맞바꾼다. 장부에는 여전히 `1-R-1-1`의 1번 칸에 부품이 있다.

```sh
python twin/sector_stock.py --db label-demo.sqlite3 init --demo
python twin/run_warehouse.py --stock-db label-demo.sqlite3 --pick-orders examples/shipping-orders.json --ship-date 2027-03-03 --swap-units 1 5
python twin/sector_stock.py --db label-demo.sqlite3 issues --open
python twin/sector_stock.py --db label-demo.sqlite3 list --sector 1-R-1-1
```

R1이 상자 위 약 4.5 cm에서 주문과 다른 `SUPPLIES`를 읽는다. 해당 상자를 선반에 두고 암을 접어 통로를 비운다. 그 칸은 피킹 대상에서 빠지고, R1은 대기 주문 중 다른 품목인 소모품을 먼저 가져간다. R2는 배정받은 왼쪽 3단의 부품 상자를 계속 운반한다. 부족한 부품은 다른 정상 칸에서 찾아 팔레트를 채운다. [두 로봇의 오배치 대응 영상](media/item-mismatch.mp4)

![R1이 같은 칸에서 읽은 선반 주소와 소모품 라벨](media/item-mismatch.png)

발견 즉시 콘솔에 `item_mismatch`가 출력된다. 실행 결과의 `misplacements`와 SQLite의 `issues` 이력에서 선반, 칸, 주문 품목, 판독 품목, 로봇과 발견 시뮬레이션 시간을 확인할 수 있다. 미해결 칸은 다음 주문에서도 보류한다. 현장에서 상자와 장부를 대조해 원래 위치로 바로잡은 뒤 해당 칸만 해제한다. 예제의 `--swap-units`는 한 번의 실행에서 물리적 위치를 맞바꾼다.

```sh
python twin/sector_stock.py --db label-demo.sqlite3 resolve 1-R-1-1 1
python twin/sector_stock.py --db label-demo.sqlite3 issues
```

정상 재고가 부족하면 검증된 상자만 적재 이력에 기록한다. SQLite의 `deferred_picks` 뷰는 주문 수량에서 실제 적재한 수량을 빼 품목별 미피킹 수량을 보여 준다. 전량 부족한 신규 주문도 등록되며 빈 카트를 부르지 않는다. 예를 들어 새 예제 재고에서 같은 오배치로 부품 3개와 소모품 1개를 주문하면 3개가 적재되고 부품 1개가 남는다. 칸을 바로잡아 해제한 뒤 재피킹하면 보관된 세 상자를 그대로 두고 부품 한 개만 추가한다.

날짜를 생략하고 주문표를 실행하면 새 주문을 출고일 순으로 먼저 처리한다. 그다음 DB에 남은 후순위 주문을 최초 등록 순서대로 한 번씩 확인한다. 주문표에서 빠진 날짜도 재피킹 대상이다. 가용 재고가 없는 주문은 카트를 이동하지 않고 다음 주문으로 넘어간다. 새로 부족해진 주문은 다음 실행부터 재시도한다. 특정 주문만 처리하려면 기존처럼 `--ship-date`를 지정한다.

```sh
python twin/run_warehouse.py --stock-db partial-demo.sqlite3 --pick-orders partial-order.json
python twin/sector_stock.py --db partial-demo.sqlite3 deferred
```

후순위 목록에는 출고일, SKU, 주문 수량(`requested`), 적재 수량(`picked`), 미피킹 수량(`missing`)이 나온다. 한 품목을 다 채우면 그 행이 목록에서 사라지고 적재 이력은 보존된다. `report`로 내보낸 HTML에서도 같은 수량을 확인할 수 있다. [부품 2개 중 1개를 담고 보관한 시점의 재고표](media/deferred-stock.html)

이 경우를 재현하려면 다음 주문을 저장소 루트의 `partial-order.json`으로 저장한다.

```json
{"orders":[{"ship_date":"2027-03-03","items":{"PARTS":3,"SUPPLIES":1}}]}
```

```sh
python twin/sector_stock.py --db partial-demo.sqlite3 init --demo
python twin/run_warehouse.py --stock-db partial-demo.sqlite3 --pick-orders partial-order.json --ship-date 2027-03-03 --swap-units 1 5
python twin/sector_stock.py --db partial-demo.sqlite3 resolve 1-R-1-1 1
python twin/run_warehouse.py --stock-db partial-demo.sqlite3 --pick-orders partial-order.json --ship-date 2027-03-03
```

| 결과 | 의미 |
|---|---|
| `passed` | 주문 수량 전체의 라벨, 적재 위치와 하중을 검증함 |
| `partial` | 일부 적재 완료. 미충족 품목과 수량은 `outstanding`에 표시 |
| `needs_review` | 가져올 수 있는 정상 재고가 없어 적재한 상자가 없음 |
| `item_unreadable` | 근접·광각 카메라 모두 실패하면 해당 칸만 보류한다. 다른 로봇은 작업을 계속하며, 라벨 확인 뒤 `resolve`로 해제한다. |

`partial`과 `needs_review`는 주문에 남은 품목이 있다는 뜻으로 종료 코드 1을 반환한다. 오배치 두 칸을 동시에 확인하려면 새 DB에서 위 명령의 상자 번호를 `--swap-units 1 4`로 바꾼다. 이 경우 두 칸을 보류하고 나머지 네 상자로 3월 3일 주문을 마친다. [오배치 두 칸과 출고 이력이 표시된 재고표](media/misplaced-stock.html)

## 재고와 후순위 순서만 빠르게 검증하기

저장소 루트에서 아래 명령을 실행한다. 임시 SQLite DB에 입고·적재 이력을 쓰고 피킹 결과를 테스트 데이터로 주입하므로 로봇 주행, 카메라 렌더링, 영상 녹화가 필요 없다.

```sh
python -m unittest discover -s tests -p test_fleet.py -k LedgerTest -v
python -m unittest discover -s tests -p test_fleet.py -k BatteryTest -v
python -m unittest discover -s tests -p test_packing.py -v
```

예를 들어 부품 한 개가 들어왔을 때 새 주문이 먼저 가져가는지, 재입고 후 보류 주문이 부족분만 채우는지, 같은 날의 주문을 다시 실행해도 상자를 두 번 차감하지 않는지 검사한다. 카메라 판독이나 접촉·견인 동작을 바꾼 경우에는 해당 동작의 시뮬레이션 테스트를 별도로 실행한다.

## 내가 넣은 물건 관리하기

직접 입고할 때는 별도 DB를 만들고 `put`으로 실제 보관할 섹터에 기록한다. 아래 예시는 1번 라인에 부품 상자 2개를 넣고 그중 1개를 3번 라인의 왼쪽 3단으로 옮긴다.

```sh
python twin/sector_stock.py --db my-stock.sqlite3 init
python twin/sector_stock.py --db my-stock.sqlite3 put 1-R-1-1 PARTS 2
python twin/sector_stock.py --db my-stock.sqlite3 move 1-R-1-1 3-L-2-3 PARTS 1
python twin/sector_stock.py --db my-stock.sqlite3 list --sku PARTS
python twin/sector_stock.py --db my-stock.sqlite3 history --sector 1-R-1-1
python twin/sector_stock.py --db my-stock.sqlite3 report --output my-stock.html
```

입고 시 상자별 고유 번호를 만들고 해당 섹터의 빈 칸부터 채운다. 이동 시 출발 섹터에서 지정 품목의 낮은 칸부터 옮기며 상자 번호를 유지한다. `list --sector 3-L-2-3`은 지금 그곳에 있는 상자를, `history --sector 1-R-1-1`은 예전에 들어왔다가 다른 곳으로 간 상자까지 보여 준다. HTML 재고표는 생성한 시점의 스냅샷이므로 갱신하려면 같은 명령으로 다시 내보낸다.

| 기록 | 저장하는 값 |
|---|---|
| 섹터 명부 | 섹터 주소, 명패의 마커 ID |
| 현재 재고 | 상자 번호, 품목 코드, 현재 섹터, 칸 번호 |
| 입고·이동 이력 | 기록 시각(UTC), 상자 번호, 출발·도착 섹터와 칸 |
| 출고 이력 | 원래 섹터와 칸, 출고일, 로봇, 카메라로 읽은 선반 주소(`scanned`)와 상자 품목(`scanned_sku`), 팔레트 칸 |

기존 DB를 열면 품목 판독 열이 추가된다. 라벨 확인을 도입하기 전의 출고 이력에는 이 값이 비어 있다.

예제에서 `history --sector 1-R-1-1`을 조회하면 부품 상자 #1과 #2의 입고 기록이 먼저 나온다. 3월 3일에는 R1이 1번 칸의 #1을, 3월 4일에는 같은 로봇이 2번 칸의 #2를 가져갔다. 지금은 빈 섹터여도 두 상자의 원래 위치와 날짜별 출고 기록을 조회할 수 있다.

## 로봇이 확인하는 것

1. 두 로봇은 서로 다른 상자를 배정받는다. 통로 진입 전에 라인과 동쪽 교차로를 예약한다. 같은 라인에 두 주문이 있으면 한 대가 기다리고, 서로 다른 라인에서는 동시에 움직일 수 있다. 팔레트 앞에서도 한 대씩 적재한다.
2. 마스트 카메라가 선반의 4×4 ArUco 마커로 주소를 읽는다. 주소가 맞으면 지정한 칸에 패드를 가져가고, 패드 옆 카메라가 상자의 5×5 마커로 품목을 읽는다. 가까이 보이는 상자 마커가 한 개이고 그 품목이 주문과 일치해야 패드를 내린다. 상자 라벨에는 사람이 읽을 수 있는 품목명도 인쇄되어 있다. [OpenCV 마커 판독 문서](https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html)
3. 패드와 지정 상자의 접촉을 확인해 들어 올린다. 팔레트 또는 아래 상자가 무게를 받고, 패드를 뗀 뒤에도 안정된 상태가 유지돼야 적재 한 건으로 센다. 마지막에는 전체 배치와 하중을 검사한다.
4. 실행이 끝나면 팔레트에서 지지와 하중을 검증한 상자만 재고에서 차감하고 출고 이력을 함께 저장한다. 오배치 상자는 원래 칸의 장부에 보류 표시가 남는다. 명패 오류나 물리 검증 실패로 중단된 실행에서는 새 출고를 기록하지 않는다. 출고가 진행 중이면 다른 입고·이동·출고 쓰기는 대기하며, 잠금 시간이 지나면 오류를 돌려준다.

주행은 시뮬레이터의 차체 위치를 사용한다. 두 차체의 중심이 1.2 m 안으로 들어오면 바퀴를 제동하고 작업을 중단한다. 출력의 `min_center_distance_m`은 차체 중심 사이의 거리다. 실제 장비에서 필요한 제동거리와 카메라 판독 정확도는 별도 측정 대상이다.

## 혼합 화물 출고

[혼합 주문 예제](../examples/mixed-cargo.json)는 3월 5일 B행으로 긴 상자 두 개, 원통 트레이 한 개, 맨원통 한 개를 요청한다. 새 DB에서 다음 순서로 실행한다.

```sh
python twin/sector_stock.py --db mixed.sqlite3 init
python twin/sector_stock.py --db mixed.sqlite3 put 1-R-2-1 LONG_BOX 2
python twin/sector_stock.py --db mixed.sqlite3 put 2-R-2-1 ROLL_TRAY 1
python twin/sector_stock.py --db mixed.sqlite3 put 3-R-2-1 BARE_ROLL 1
python twin/run_warehouse.py --stock-db mixed.sqlite3 --pick-orders examples/mixed-cargo.json
python twin/sector_stock.py --db mixed.sqlite3 history
python twin/sector_stock.py --db mixed.sqlite3 refusals
```

[84초 출고 영상](media/mixed-dispatch.mp4)의 00:38~00:41에는 R1이 맨원통의 태그를 읽고 양쪽 손가락을 닫아 선반에서 들어 올리는 장면이 나온다. 화면 아래의 좌우 접촉력은 N 단위다.

장비 없이 혼합 출고와 실패 조건만 다시 검사하려면 저장소 루트에서 다음 명령을 실행한다. 테스트는 별도 SQLite DB와 화면에 표시하지 않는 카메라 렌더링을 사용한다.

```sh
python -m unittest discover -s tests -p "test_mixed_cargo.py" -v
```

긴 상자는 두 단까지 쌓는다. 트레이와 맨원통은 바닥에 한 단만 배정한다. 트레이 안 원통과 맨원통은 각각 독립된 강체다. 트레이는 내용물의 품목 태그를 읽은 뒤 탭을 흡착한다. 맨원통은 양쪽 손가락의 접촉을 확인해 들어 올리고 고정 받침 사이에 놓는다. 긴 상자 두 개와 원통 트레이, 맨원통을 함께 실으면 `pallet_load_kg`은 약 0.890 kg이다. `jaw_contacts_n`은 두 손가락의 접촉력, `pallet_load_n`은 운반 후 카트의 수직 지지력을 N으로 기록한다.

지름 5.2 cm, 길이 16 cm인 맨원통 한 개에는 폭 18 cm, 깊이 21 cm의 자리를 배정한다. 폭에는 벌린 손가락이 빠져나갈 공간이, 깊이에는 양 끝의 고정 턱과 내려놓을 때의 위치 오차가 포함된다. 원통이 한쪽 턱에 걸쳐 기울어진 채로 있으면 적재 완료로 기록하지 않는다.

목적지 QR 불일치, 판독 실패, 브레이크 풀림으로 적재가 거부되면 `refusals`에서 출고일, 로봇, 화물, 목적지, 판독값과 사유를 조회할 수 있다. 같은 날짜와 목적지의 완료 주문을 다시 실행하면 `already_dispatched`를 반환한다.

`python twin/sector_stock.py --db warehouse.sqlite3 attempts`로 중단된 운행까지 조회한다. `remaining_to_commit`은 그 시도 직후 장부에 아직 반영하지 못한 품목과 수량이다. [오배치 재현과 고정물 우회](NAVIGATION.md)에서 실패 이력, 정렬 보정과 카트 복귀를 함께 확인할 수 있다.

## 데모 영상 녹화

카메라 판독과 팔레트 적재를 한 화면에 담으려면 아래 명령을 실행한다. 녹화기는 시작할 때의 재고를 읽으므로 촬영용 DB에는 필요한 물건을 미리 채워 둔다. 여러 번 촬영해도 촬영용 재고는 그대로다. 결과는 1280 × 720, 24 fps의 MP4 파일이다.

```sh
python -m pip install "Pillow>=10.1" imageio-ffmpeg==0.6.0
python twin/sector_stock.py --db recording.sqlite3 init --demo
python twin/record_fleet.py --stock-db recording.sqlite3 --pick-orders examples/shipping-orders.json --ship-date 2027-03-03 dispatch.mp4
python twin/record_fleet.py --stock-db recording.sqlite3 --pick-orders examples/shipping-orders.json --ship-date 2027-03-03 --swap-units 1 5 wrong-item.mp4
```

혼합 주문을 촬영하려면 위 혼합 예제에서 세 품목을 입고한 직후, 출고 명령을 실행하기 전에 다음 명령을 사용한다. 원통을 집는 장면에서 카메라가 그리퍼로 접근한다.

```sh
python twin/record_fleet.py --stock-db mixed.sqlite3 --pick-orders examples/mixed-cargo.json --ship-date 2027-03-05 --destination B mixed-dispatch.mp4
```

## 라벨 보류 비교 실습

[학생용 실습](dispatch-lab.html)에서 정상 주문을 살펴본 뒤, R1의 품목 라벨을 가리거나 원통 트레이와 위치를 바꿔 보자. 예측을 선택하면 같은 주문에서 측정한 카메라 판독과 R2의 적재 시점을 볼 수 있다. 실제 모델로 세 기록을 다시 만들려면 저장소 루트에서 다음 명령을 실행한다.

```sh
python twin/dispatch_lab.py docs/dispatch-lab.html
```

## 사진으로 만든 상자 출고하기

1. [사진 화물 도구](photo-cargo.html)에서 정면·옆면 사진을 넣고 실측 높이와 질량을 입력한다. 옆면 대신 잰 깊이도 입력할 수 있다. 충돌 모양을 **상자**로 선택한다.
2. ‘이 상자를 출고 품목으로 등록하기’에서 SKU, 다른 품목과 겹치지 않는 마커 번호(5~49), 상단 허용 하중을 입력한다. 사진의 폭·깊이와 실측값을 대조한 후 JSON을 저장한다. 흡착 상자의 허용 치수는 긴 변 8~22 cm, 짧은 변 8~16 cm, 높이 3.5~9 cm이며 질량은 0.080~0.300 kg이다. 상단 하중 0은 단층 적재다.
3. 아래처럼 입고한 뒤, [출고 주문표](shipping-orders.html)에 **같은 JSON**을 불러와 목적지와 수량을 저장한다. 사진에서 등록한 치수로 트윈이 상자를 만들고 해당 마커를 붙인다. 형상 XML은 순회·선반 실험에서도 쓸 수 있다. [사진 도구에서 저장한 TEA_BOX 예시](../examples/cargo/TEA_BOX.json)

```sh
python twin/sector_stock.py --db warehouse.sqlite3 init
python twin/sector_stock.py --db warehouse.sqlite3 register TEA_BOX.json
python twin/sector_stock.py --db warehouse.sqlite3 catalog
python twin/sector_stock.py --db warehouse.sqlite3 put 1-R-2-1 TEA_BOX 1
python twin/run_warehouse.py --stock-db warehouse.sqlite3 --pick-orders shipping-orders.json
```

## 한 목적지의 카트를 나누고 이어 싣기

주문표와 실행기는 카트마다 바닥 면적, 적층 지지와 32개 상한을 검사한다. 한 카트에 들어가지 않으면 같은 목적지에 번호를 붙여 배정한다. 예를 들어 원통 트레이 10개는 9개와 1개로 나뉜다. 주문표는 카트 순서를 미리 보여주고 실제 번호는 DB가 해당 목적지의 마지막 번호 다음부터 부여한다. 카트 하나에 QR 하나가 붙으며 분할한 B행 카트의 첫 두 대의 판독값은 `CART:B-01`, `CART:B-02`다. 같은 B행이어도 카트 번호가 다르면 그립을 풀지 않는다.

분할 계획은 첫 피킹 전에 SQLite에 기록한다. 한 카트가 보관장에 있어도 나머지 카트는 독립적으로 처리한다. 같은 주문표로 다시 실행하면 기존 카트의 자리와 적재 수량을 복원해 부족분만 채운다. 이송 레인은 카트를 한 대씩 반입하고 보관장·출고장은 인계 지점으로 모델링한다. 작은 주문으로 나눠 보는 실습은 `--cart-limit 2`를 사용한다. 등록된 주문은 재실행할 때 처음 나눈 계획을 따른다.

```sh
python twin/run_warehouse.py --stock-db warehouse.sqlite3 --pick-orders shipping-orders.json --cart-limit 2
python twin/sector_stock.py --db warehouse.sqlite3 cart
python twin/sector_stock.py --db warehouse.sqlite3 deferred
python twin/sector_stock.py --db warehouse.sqlite3 history
```
