# isaac-sim: VR 원격조작 + VLM/VLA 연구

Isaac Sim에서 로봇팔(UR5, ViperX 300)을 VR(Vive Pro)로 조작해 시연 데이터를 모으고, 그 데이터로 VLM/VLA를 연구하기 위한 저장소.

## 하드웨어
| 구분 | 장비 |
|---|---|
| 시뮬레이션/학습 | ASUS Ascent GX10 (GB10, aarch64, 128GB 통합 메모리, DGX OS 7.5.0, 드라이버 580.178.04) |
| 로봇팔 | UR5, ViperX 300 |
| VR | HTC Vive Pro (SteamVR는 x86 전용 → 별도 x86 PC 필요) |
| 카메라 | Orbbec Femto Bolt, Intel RealSense |

## GX10 환경 (확인 완료)
- Isaac Sim **5.1.0-rc.19**: `~/nvidia/isaac`
- 내장 Python 3.11.13, PyTorch 2.7.0+cu128, CUDA 정상
- PhysX GPU / CPU 모두 정상 (`scripts/00_test_physx.py`)

## 스크립트 (Isaac Sim 폴더에서 실행)
```bash
cd ~/nvidia/isaac
./python.sh ~/projects/isaac-sim/scripts/00_test_physx.py gpu   # 물리 확인
./python.sh ~/projects/isaac-sim/scripts/01_ur5_ik.py            # UR5 IK (GUI, 빨간 큐브 드래그)
./python.sh ~/projects/isaac-sim/scripts/01_ur5_ik.py --headless --circle --steps 600
```

## 로드맵
- [x] Isaac Sim 설치·물리 확인
- [x] UR5 IK 추종 (`01_ur5_ik.py`) — 원 궤적 평균 오차 0.5 mm, 최대 1.0 mm, IK 실패 0/600
- [ ] 키보드 원격조작 + 그리퍼
- [ ] 카메라(RealSense D455 / Femto Bolt) 배치
- [ ] VR: x86 PC(SteamVR) → 네트워크 → GX10 목표 자세
- [ ] 시연 데이터 기록 (LeRobot 형식, 언어 지시 포함)
- [ ] ViperX 300 URDF 가져오기
- [ ] VLM 계획기 / VLA 파인튜닝 실험
