# build4all_andrew

BUILD 4 ALL 해커톤 프로젝트: **물류센터 모바일 휴머노이드 디지털 트윈** (MuJoCo).
궤도형(물렁한 서스펜션) 베이스 + Unitree G1 상체(손 포함)로 비정형 물체를 다룬다. 하드웨어 없이 로봇/IoT를 배우는 것이 목표.

- 마감: 2026-12-13 13:00 (GMT+9)
- 심사 기준: [JUDGING_CRITERIA.md](JUDGING_CRITERIA.md)

## 준비
```
pip install -r requirements.txt
git clone --depth 1 https://github.com/google-deepmind/mujoco_menagerie.git third_party/mujoco_menagerie
```

## 실행
```
python twin/build_scene.py                       # 장면 컴파일 확인
python twin/render_check.py 2.0 out.png          # 시뮬레이션 후 PNG 렌더
python twin/run_twin.py [--viewer]               # 초기 2관절 팔 프로토타입(JSON 텔레메트리)
```

## 현재 상태
- `twin/build_scene.py`: G1에서 다리 제거 + 직접 만든 5지 손(새끼손가락 지지) 교체 후 궤도 베이스(8 로드휠, 슬라이드 스프링 서스펜션)에 장착, 선반 및 비정형 물체 5종(상자, 병, 바나나형, 자루, ㄱ자 브래킷)
- 장면 컴파일·정지 안정성·렌더 확인 완료
- 미구현: 베이스 주행 제어, 팔/손 잡기 동작, 가상 IoT 텔레메트리, 대시보드

단계별 단점/한계/확장점: [docs/STAGES.md](docs/STAGES.md)`n`n## TODO
- 차동 구동 제어로 선반 앞까지 이동
- 팔 IK + 핸드 파지(비정형 물체)
- 가상 IoT 센서 발행(MQTT/JSON) + 대시보드
- 3분 데모 영상

> 걷기(보행)는 구현하지 않는다. 물류센터 환경에 맞게 궤도 이동으로 대체.

