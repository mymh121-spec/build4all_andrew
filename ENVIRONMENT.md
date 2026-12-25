# build4all_andrew 실행 환경과 의존성

**창고 시뮬레이션에는 Python 패키지와 Unitree G1 모델이 필요합니다.** 실물 로봇, 외부 API 키, LLM, Rust/Cargo는 필요하지 않습니다. `--cargo-model`의 `cargo`는 운반할 화물을 가리킵니다.

## 필수 의존성

| 항목 | 필요한 이유 |
|---|---|
| Python과 pip | Windows의 Python 3.10과 [CI](.github/workflows/inventory.yml)의 Python 3.11에서 검증한 경로입니다. |
| [requirements.txt](requirements.txt) | `mujoco==3.17.0`으로 물리 시뮬레이션을 실행하고 `opencv-python-headless==4.11.0.86`으로 카메라 영상을 분석합니다. NumPy는 함께 설치됩니다. |
| [Unitree G1 모델과 메시](https://github.com/google-deepmind/mujoco_menagerie/tree/526cc497b73413ecd990200b926be9357c6e6b26/unitree_g1) | [장면 생성기](twin/build_scene.py)가 읽는 외부 자료입니다. 기본 저장소에는 포함되지 않습니다. 아래 다운로드 절차에 Git을 사용합니다. |
| 그래픽 환경 | `--viewer`로 창을 띄우려면 화면과 OpenGL 환경이 필요합니다. 창을 닫고 실행하는 경우에도 로봇이 카메라로 태그를 읽을 때는 렌더링 환경이 필요합니다. |

## 기본 실행

저장소 루트에서 아래 명령을 실행합니다. 첫 설치에는 인터넷 연결이 필요합니다. Windows PowerShell 예시이며, Linux에서는 `source .venv/bin/activate`로 가상환경을 활성화합니다.

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

처음 준비할 때 아래 명령으로 프로젝트에서 검증한 버전의 모델을 받습니다. 기존에 같은 버전의 모델을 설치했다면 이 단계는 생략합니다.

```sh
git clone --filter=blob:none --no-checkout https://github.com/google-deepmind/mujoco_menagerie.git third_party/mujoco_menagerie
git -C third_party/mujoco_menagerie sparse-checkout set unitree_g1
git -C third_party/mujoco_menagerie checkout --detach 526cc497b73413ecd990200b926be9357c6e6b26
```

`third_party/mujoco_menagerie/unitree_g1/g1_with_hands.xml`과 같은 폴더 아래의 메시 파일을 유지합니다. 다음 명령으로 네 통로 창고를 엽니다.

```sh
python twin/run_warehouse.py --four-aisles --viewer
```

## 선택 의존성

| 기능 | 추가로 준비할 항목 |
|---|---|
| [입고·출고와 재고 이력](docs/FLEET.md) | Python 내장 SQLite와 쓰기 가능한 로컬 DB 경로를 사용합니다. DB 서버는 필요하지 않습니다. |
| [사진으로 화물 만들기](docs/photo-cargo.html)와 HTML 재생 | 최신 브라우저에서 HTML 파일을 엽니다. 이미 만들어진 재생 기록을 보는 데는 MuJoCo를 설치할 필요가 없습니다. |
| MP4 녹화 | `python -m pip install "Pillow>=10.1" imageio-ffmpeg==0.6.0`을 실행합니다. [녹화 스크립트](twin/record_demo.py)에서 사용합니다. |
| [Blender 장면 변환](docs/REAL2SIM.md) | 별도 Python 3.13 환경에 `bpy==5.3.1`을 설치합니다. 예제 장면을 실행할 때는 생략할 수 있습니다. |
| 브라우저 자동 검사 | Chromium, Chrome 또는 Edge가 필요합니다. 자동으로 찾지 못하면 `CHROME_BIN`에 브라우저 실행 파일 경로를 지정합니다. |

## 외부 API와 키

패키지와 G1 자료를 준비한 뒤에는 기본 시뮬레이션과 재고 처리를 로컬에서 실행합니다. GitHub에서 공개 모델을 내려받는 단계에 별도의 서비스 API 키를 등록할 필요는 없습니다. 외부에서 만든 화물 파일을 가져오는 절차는 [화물 실습](docs/CARGO_LAB.md)을 참고합니다.

## 설치 확인과 테스트

```sh
python -c "import mujoco, cv2; print(mujoco.__version__, cv2.__version__)"
python -m unittest discover -s tests -p test_fleet.py -k LedgerTest -v
python -m unittest discover -s tests -p test_fleet.py -k return_cross -k both_low_wait -v
```

첫 번째 테스트는 G1 자료 없이 재고 처리와 동시 출고 제어를 검사합니다. 두 번째 테스트는 G1 장면을 구성하고 복귀와 충전 동작을 검사합니다.

기본 전체 검사는 `python -m unittest discover -s tests -v`입니다. 시간이 오래 걸리는 물류 시나리오는 `LONG_FLEET_TESTS=1`을 설정하면 포함됩니다. Blender 연동 검사는 `BLENDER_PYTHON`에 `bpy`를 설치한 Python 실행 파일의 절대 경로를 지정합니다.

[README로 돌아가기](README.md)
