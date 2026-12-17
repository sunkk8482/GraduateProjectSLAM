# 화재 대피 유도 로봇

LiDAR와 SLAM을 이용해 지도를 만들고, Nav2로 순찰하다가 대피 요청을 받으면 출구까지 안내하는 ROS 2 프로젝트입니다.

현재 Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic을 대상으로 개발하고 있습니다. 가상 로봇에서 지도 작성, 순찰, 대피 목표 이동과 순찰 복귀를 시험했습니다. 마이크 입력, 버튼, 음성 안내 기능은 구현되었으나 실제 하드웨어에서는 아직 검증되지 않았습니다.

## 프로젝트 구조

```text
ros2_ws/
  src/evacuation_robot/  # 로봇 모델, 실행 구성, 주행 설정과 임무 노드
  tools/                 # 시뮬레이션 및 통합 시험 스크립트
  licenses/              # 제3자 라이선스
  README.md              # 설치, 빌드, 시뮬레이션 및 실행 방법
  THIRD_PARTY.md         # 제3자 구성요소 출처
```

설치와 실행은 [ROS 2 작업 공간 안내](ros2_ws/README.md)를 참고하세요.
