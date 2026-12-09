# build4all_andrew

BUILD 4 ALL 해커톤 프로젝트: 하드웨어 없이 로봇/IoT를 배우는 **MuJoCo 디지털 트윈**.

- 마감: 2026-12-13 13:00 (GMT+9)
- 심사 기준: [JUDGING_CRITERIA.md](JUDGING_CRITERIA.md)

## 실행
```
pip install -r requirements.txt
python twin/run_twin.py            # 헤드리스, JSON 텔레메트리 출력
python twin/run_twin.py --viewer   # MuJoCo 뷰어
```

## 현재 상태 (프로토타입)
- `twin/arm.xml`: 2관절 로봇팔 (관절 위치 센서 + 끝점 위치 센서)
- `twin/run_twin.py`: 사인파 명령으로 구동하고 센서값을 0.5초마다 JSON으로 출력

## TODO
- 주제 확정 (CS 교육 / 접근성 / 지역사회 문제)
- 오픈소스 로봇 모델 적용 (`mujoco_menagerie`)
- 가상 IoT 센서 + MQTT 연동, 대시보드
- 3분 데모 영상
