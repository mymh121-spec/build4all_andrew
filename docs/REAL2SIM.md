# 촬영한 공간과 생성 부품으로 적재 시험하기

## 구현 계획과 판정 기준

기존 두 로봇이 같은 선반의 상자 한 개를 P-01에 옮기는 시험을 기준으로 한다. 실험마다 새 장면을 만들고 창고 DB를 열지 않는다.

| 순서 | 입력과 적용할 기능 | 통과 기준 |
|---|---|---|
| 1. [AHa-3D](https://github.com/KevinXu02/aha-3d) | 복원 결과의 Blender 장면에서 고른 기둥·벽·장애물을 추출한다. 단위, 기준점, 수평 회전을 창고 좌표에 맞추고 물리 충돌용 상자로 변환한다. | 원점과 회전을 바꾼 예제의 위치·크기가 일치한다. 통로가 막히면 접촉한 물체 이름과 중단 사유가 남는다. |
| 2. [Dust](https://github.com/Sandflow-ai/comfyui-dust) | GLB의 하위 메시를 합쳐 지정한 실측 길이에 맞춘다. 선반, 흡착기 또는 카트에 부착해 움직이는 외형을 확인한다. | 원본 부품 비율을 유지하고 잘못된 치수는 거부한다. 외형을 붙인 뒤 로봇 질량과 기존 접촉 형상은 유지한다. |
| 3. [AA-Robotics](https://artificialanalysis.ai/articles/aa-robotics) 응용 | 기존 적재 시험의 사건으로 진척도와 완료를 구분한다. 기본 장면과 변경 장면을 같은 조건으로 반복한다. | 두 로봇의 성공률, 부분 점수, 모의 시간, 위치 오차, 배터리 소모량과 실패 원인을 나란히 비교할 수 있다. 접촉과 시간 초과는 성공에 포함하지 않는다. |
| 4. 통합 검증 | 기본 창고, 진로가 열린 장면, 막힌 장면을 나눠 실행한다. | 변환부터 MuJoCo 적재·접촉까지 재현하고 기존 시험의 동작을 유지한다. |

이 실험은 사진 복원과 부품 생성 이후의 결과물을 활용한다. AI가 만든 Python 프로그램을 시뮬레이터에서 실행하지 않는다. 점수는 창고 과제에 맞춘 자체 기준이며, 실제 로봇 팔을 사용한 공식 평가 점수와 비교할 수 없다.

## 1. 바로 실행하기

[기본 설치](../README.md#준비)를 마친 뒤 저장소 루트에서 실행한다. 예제는 Blender나 추가 모델이 필요 없다. 기본 창고는 그대로 두고 `--scene`으로 선택한 물체만 추가한다.

### 창고 통로 예제

![R1의 대기 위치와 랙 사이에 임시로 놓인 팔레트와 상자 세 개](media/staged-pallet.png)

```powershell
python.exe twin/scene_preview.py examples/real2sim/staged-pallet.json --output real2sim-local/pallet-view
python.exe twin/robot_probe.py --robot R1 --scene examples/real2sim/conveyor.json --avoid-fixtures
python.exe twin/robot_benchmark.py --scene examples/real2sim/staged-pallet.json --scene examples/real2sim/parked-equipment.json --avoid-fixtures --timeout 195
```

아래는 선반 `1-R-2-3` 첫 칸, 상자 0.300kg, 배터리 100%에서 로봇별로 따로 실행한 결과다. 시간은 시뮬레이션 시작부터 적재 확인 또는 정지까지 측정했다.

| 장면 | 주행 판단 | 결과 |
|---|---|---|
| [통로 옆 랙과 하단 적재물](../examples/real2sim/rack-aisle.json) | R1이 랙 옆 통로를 따라 직진 | 110.93초에 적재 |
| [고가 컨베이어](../examples/real2sim/conveyor.json) | 벨트 하단 1.40m와 양쪽 지지대 간격을 확인하고 R1 직진 | 110.93초에 적재 |
| [임시 적치 팔레트](../examples/real2sim/staged-pallet.json) | R1이 팔레트와 상자 세 개를 우회 | 122.79초에 적재 |
| [주차된 지게차와 운반 카트](../examples/real2sim/parked-equipment.json) | R1은 지게차 포크와 차체 때문에 경로 없음, R2는 카트 우회 | R1은 4.24초에 접촉 전 정지, R2는 130.11초에 적재 |

장비와 적치물은 이 시험에서 고정돼 있다. 지게차의 움직임이나 운전자의 행동은 모사하지 않는다. 랙은 파란색, 가로 보는 주황색, 팔레트와 화물은 갈색 계열이다. 장면 이름의 `rack/`, `beam/`, `conveyor/`, `pallet/`, `cargo/`, `forklift/`, `cart/` 접두어가 표시 색상을 정한다.

`--avoid-fixtures`를 켜면 대기 위치와 교차로 사이에서 출발·복귀할 때 각각 로봇 형상의 최상단을 계산한다. 장착 부품과 승강축의 남은 이동량을 반영하고 위쪽으로 0.10m를 더 확보한다. 이 높이에 걸리는 물체를 수평면에 투영해 경로를 찾는다. `transits`에서 높이, 여유, 직선 경로를 막은 물체와 직진·우회·경로 없음 판정을 확인한다. 이 여유는 실습용 설정이다.

### 고정물 접촉과 장착판 비교

[접촉 대조군](../examples/real2sim/blocked.json)은 벽과 직육면체 장착판으로 구성된다.

```powershell
python.exe twin/scene_preview.py examples/real2sim/blocked.json --output real2sim-local/sample-view
python.exe twin/robot_probe.py --scene examples/real2sim/blocked.json --robot R1 --timeout 8
python.exe twin/robot_benchmark.py --scene examples/real2sim/blocked.json --timeout 150 --output real2sim-local/sample-results
```

- 미리보기에서 갈색 벽, 청록색 판의 방향과 위치를 확인한다. 카트는 P-01에 있고 선반은 비어 있다. 장착판은 로봇의 흡착 패드 위에 있다.
- 두 번째 명령에서 R1은 벽에 닿고 `fixture_contact`로 중단한다. 단일 시험은 미완료 시 종료 코드 1을 준다. `--viewer`를 붙이면 동작을 볼 수 있다.
- 세 번째 명령은 기본 창고도 함께 돌린다. 각 로봇을 한 대씩 새 장면에서 시험하고 `benchmark.md`와 `benchmark.json`을 만든다. 보고서가 정상 생성되면 실패 사례가 있어도 종료 코드는 0이다. 기본 출력 폴더는 `real2sim-local/results`다. `runs/<실행 ID>/`에 실행별 원본을 보관한다. 출력 폴더의 `status.json`이 `complete`이고 보고서의 실행 ID와 일치하는지 확인한다. 실패하거나 중단된 경우 직전 성공 보고서가 남을 수 있다.

## 2. Blender 변환 환경

MuJoCo는 기존 Python에서 실행한다. Blender의 [bpy 5.3.1](https://pypi.org/project/bpy/5.3.1/)은 Python 3.13 전용 환경에 둔다. 이 절은 실제 파일을 변환할 때만 필요하다. 아래 예시는 Windows PowerShell과 uv를 사용한다. 이미 환경이 있으면 설치 두 줄을 건너뛴다.

```powershell
uv venv --python 3.13 .real2sim/bpy
uv pip install --python .real2sim/bpy/Scripts/python.exe bpy==5.3.1
$bp = (Resolve-Path .real2sim/bpy/Scripts/python.exe).Path
$env:BLENDER_USER_RESOURCES = Join-Path (Get-Location) '.real2sim/config'
$env:PYTHONUTF8 = '1'
```

원본, 생성 파일, 시험 결과는 Git에서 제외한 `.real2sim/`과 `real2sim-local/` 아래에 둔다. 아래 변환은 로컬에서 실행하며, Blender 파일을 열 때 내장 스크립트 자동 실행을 끈다. 신뢰할 수 있는 파일만 사용한다.

### AHa-3D에서 가져오는 공간

[AHa-3D의 촬영·복원 절차](https://github.com/KevinXu02/aha-3d#readme)로 얻은 `.blend` 또는 `scene` 필드가 있는 `materials_result.json`을 `--aha`에 전달한다. JSON의 상대 경로는 그 파일이 있는 폴더를 기준으로 해석한다. 다른 PC로 옮긴 뒤 원래 절대 경로가 맞지 않으면 `.blend`를 직접 지정한다.

```powershell
& $bp twin/convert_scene.py --aha .real2sim/office48.blend --list-objects
& $bp twin/convert_scene.py --aha .real2sim/office48.blend --object structure/back_left --anchor-m 0.52 0.095 0 --place-m 7.3 -3.5 0 --yaw-deg 90 --output real2sim-local/wall.json
```

1. `--object`에 고정할 메시 이름을 하나씩 지정한다. 여러 물체를 쓸 때 옵션을 반복한다. 기존 바닥과 선반이 중복되지 않도록 선택한다.
2. Blender 장면의 길이 단위와 부모 변환, 모디파이어를 반영한다. `--anchor-m`은 원본의 기준점, `--place-m`은 그 점을 놓을 창고 좌표다. 기준점을 중심으로 Z축을 따라 `--yaw-deg`만큼 회전한다. 촬영 축척은 아는 길이와 먼저 대조한다.
3. 기본 변환은 메시마다 수직 상자 하나를 만든다. 랙 하나에 기둥과 가로 보가 함께 들어 있으면 `--object pallet_rack --split pallet_rack`처럼 실제 메시 이름을 두 옵션에 지정한다. 높이별로 가로와 깊이 양쪽의 투영 구간을 분리해 앞뒤 기둥 사이의 빈 공간을 보존한다. 높이 경계는 최대 65개, 전체 고정물은 최대 256개다. 두께가 1mm 미만인 평면에는 미리 두께를 준다. 경사면이나 곡면, 두 방향 모두 투영이 겹치는 구조는 크게 잡힐 수 있으므로 미리보기로 확인한다.
4. 고정물과 접촉하면 시험을 종료한다. `fixture_contact.object`는 원본 이름 또는 분할 번호가 붙은 이름이고 `body`와 `root`는 접촉한 부품과 상위 물체다. `--avoid-fixtures`를 붙이면 대기 위치와 교차로 사이의 [외곽 우회 경로](NAVIGATION.md)를 찾는다.

### Dust로 만드는 장착판

[공식 ComfyUI 노드](https://github.com/Sandflow-ai/comfyui-dust)와 Dust 2B 가중치가 설치된 환경에서 [장착판 생성용 API 그래프](../examples/real2sim/dust-bracket.api.json)를 사용할 수 있다. 80 × 40 × 6mm 판에 네 구멍을 요청하도록 설정했다. [모델 카드](https://huggingface.co/Sandflow/dust-research-v1-2b)의 라이선스와 공식 노드의 생성 코드 실행 조건을 확인한다. 그림을 입력할 때는 공식 `dust_image_to_glb` 예제도 쓸 수 있다.

아래 첫 블록은 로컬 ComfyUI에서 실제 생성을 시작한다. 이미 GLB가 있다면 생략한다. [ComfyUI API](https://docs.comfy.org/development/comfyui-server/comms_routes)의 큐 접수 후 실행이 끝나면 `ComfyUI/output/3d/`에서 결과를 확인한다.

```powershell
$graph = Get-Content examples/real2sim/dust-bracket.api.json -Raw -Encoding UTF8 | ConvertFrom-Json
$body = @{prompt=$graph} | ConvertTo-Json -Depth 20
Invoke-RestMethod -Method Post -Uri 'http://127.0.0.1:8188/prompt' -Body $body -ContentType 'application/json'
```

결과를 `.real2sim/bracket.glb`로 준비하고 치수와 구멍 위치를 검사한다. 아래 명령은 두 로봇의 흡착기 상단에 같은 부품을 붙인다.

```powershell
& $bp twin/convert_scene.py --dust .real2sim/bracket.glb --size-mm 80 --mount R1_pick_boom --mount R2_pick_boom --offset-mm 45 330 33 --output real2sim-local/plate.json
python.exe twin/scene_preview.py real2sim-local/plate.json
```

- Blender가 GLB의 축을 변환한 후 메시를 합친다. 회전 전 외접 상자의 가장 긴 변에 `--size-mm`를 맞추며 세 축에 같은 배율을 쓴다. `--rotate-deg X Y Z`로 방향을 조절하고, `--offset-mm`로 부품 중심을 장착 대상의 로컬 원점에서 옮긴다.
- 한 장면에 한 종류의 GLB를 쓸 수 있다. `--mount`는 `R1_pick_boom`, `R2_pick_boom`, `roll_cage`, `rack_0`~`rack_4` 중에서 반복 지정한다. 정점은 10만 개, 삼각형은 20만 개까지 지원한다.
- 청록색 단일 외형으로 표시한다. 질량과 접촉은 기존 부품이 담당한다. `part_clearance`에 장착 위치별 최소 간격, 상대 물체, 관측 시각과 표본 수를 기록한다. 0.05초마다 다른 조립체의 물리 형상과 부품의 볼록 껍질 사이를 검사한다. 100mm 이내 관측값이 없으면 `null`, 5mm 이하면 `within_5mm`가 참, 음수면 관측한 형상이 겹쳤다는 뜻이다. 성공 점수와 별개다. 같은 조립체 내부, 표본 사이의 접촉, 오목한 부분의 실제 여유, 강도나 공차는 확인할 수 없다.

## 3. 기본·개방·차단 장면 비교

공식 저장소의 [사무실 예제](https://github.com/KevinXu02/aha-3d/blob/main/examples/office48/whitebox.blend)와 [Sand3D 브래킷](https://github.com/Sandflow-ai/sand3d/blob/main/site/assets/examples/start_bracket.glb)을 각각 `.real2sim/office48.blend`, `.real2sim/bracket.glb`에 준비한다. 이 브래킷은 Sand3D 예제이며 위 Dust 프롬프트의 추론 결과와 구멍 개수가 다르다.

```powershell
$options = @('twin/convert_scene.py', '--aha', '.real2sim/office48.blend',
    '--object', 'structure/back_left', '--anchor-m', '0.52', '0.095', '0', '--yaw-deg', '90',
    '--dust', '.real2sim/bracket.glb', '--size-mm', '80', '--mount', 'R1_pick_boom',
    '--mount', 'R2_pick_boom', '--offset-mm', '45', '330', '33')
& $bp @options --place-m -6 -2.7 0 --output real2sim-local/open.json
& $bp @options --place-m 7.3 -3.5 0 --output real2sim-local/blocked.json
python.exe twin/scene_preview.py real2sim-local/blocked.json
python.exe twin/robot_benchmark.py --scene real2sim-local/open.json --scene real2sim-local/blocked.json --timeout 150
```

벽의 크기는 1.20 × 0.16 × 2.60m, 브래킷은 정점 684개와 삼각형 1,220개였다. Windows, MuJoCo 3.17.0, bpy 5.3.1에서 선반 `1-R-2-3` 첫 칸, PARTS 0.300kg, 시작 잔량 100%로 각 조건을 한 번씩 실행했다.

| 장면 | R1 | R2 |
|---|---|---|
| 기존 창고 | 100점 · 110.93초 · 10.96mm | 100점 · 115.56초 · 11.43mm |
| 브래킷 장착, 벽은 진로 밖 | 100점 · 110.93초 · 10.96mm | 100점 · 115.56초 · 11.43mm |
| 브래킷 장착, R1 진로 차단 | 0점 · 5.94초에 R1_wheel_R0과 벽 접촉 | 100점 · 115.56초 · 11.43mm |

## 4. 점수를 읽는 법

| 관측 결과 | 점수 |
|---|---:|
| 출발 전 또는 집기 전 종료 | 0 |
| 상자를 들어 선반에서 띄움 | 30 |
| 카트 앞 정렬과 QR 확인을 마치고 하강 시작 | 60 |
| 그립 해제 후 상자가 자리를 잡아 적재 기록 생성 | 100 |

시간 초과에는 도달한 단계의 점수를 준다. 주행 중 로봇 간 접촉이나 추가 고정물 접촉은 0점이다. 시작 시 고정물이 이미 겹친 경우와 실행 오류, 취소는 제외 사유를 남기고 성공률과 평균 점수의 분모에서 뺀다. 유효 시험이 없으면 성공률을 공란으로 표시한다. 성공률은 100점 건수를 유효 시험 수로 나눈 값이고 평균 시간과 위치 오차는 성공 건에서 계산한다. 카트 견인과 최종 출하는 [별도 시험](NAVIGATION.md)에서 확인한다.

`--sector 1-R-2-3 4-R-2-3 --mass-kg 0.240 0.300 --repeat 2`를 붙이면 장면마다 로봇별로 8회 측정한다. 같은 초기 상태를 반복하면 동일한 결과가 나올 수 있다. 현장 성공률을 추정하려면 물건 위치와 질량, 초기 자세가 다른 조건도 필요하다.

### 자동 검사

```powershell
$env:BLENDER_PYTHON = (Resolve-Path .real2sim/bpy/Scripts/python.exe).Path
python.exe -m unittest discover -s tests -p test_real2sim.py -v
```

`BLENDER_PYTHON`이 없으면 Blender 파일을 만들고 다시 읽는 시험 한 건만 건너뛴다. 다른 시험에서는 좌표 변환, 잘못된 메시 입력, 부품 질량·관성 보존, 벽 접촉, 부분 점수와 성공 집계를 확인한다.
