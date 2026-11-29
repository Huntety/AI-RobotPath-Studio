# Phase 4 경로 계획과 시간 궤적

2026-11-30 사용자 승인. feature/phase-04-motion-planning에서 진행한다.
기존 공용 Python/test 가상환경과 Phase 3의 RobotModel/FK/FCL을 사용한다.
실제 장비 구동/제조사 코드 출력 및 Phase 5 파지 계획은 포함하지 않는다.

## 작업 구분
1. Task 4.1: 관절 공간 RRT-Connect, checked shortcut, 전체 경로 재검증, 입력 context.
2. Task 4.2: 명시적 속도/가속도 한계와 5차 시간 보간, analytic extrema, 궤적 재검증.
3. Task 4.3: 시작/목표/설정/탐색 tree·TCP 경로/취소/재생/관절 그래프와 저장·무효화 GUI.
4. Task 4.4: 장애물 우회·시간 한계·실제 GUI 통합/회귀, Windows/wheel/CI/v0.4.0.

## Task 4.1 구현
- 관절 이름 순서의 N차원 공간에서 두 tree를 번갈아 확장한다. 거리/step은 각 관절의
  유한 sampling range로 정규화하며 회전/직동의 숫자 크기를 혼동하지 않는다.
- revolute/prismatic은 모델 한계를 사용한다. continuous는 요청한 두 값 주변의 유한 창을
  사용하며 물리 한계로 표시하거나 임의 shortest-angle wrap을 적용하지 않는다.
- start/goal과 모든 accepted edge를 Phase 3 FCL conservative envelope로 검사한다.
  Shortcut은 더 짧은 연결만 시도하고 충돌 검사 후에만 적용한다. 단축 후 모든 edge를 새로 검사한다.
- 시간/반복/node/edge/누적 sample 예산과 사용자 취소를 지원한다. 실패는 탐색 예산 내 실패이며
  경로 부재의 증명이 아니다. 누락 형상/불완전 검사/예산 초과 결과는 유효 경로가 아니다.
- JointPath는 시간 없는 q 배열이다. MotionContext는 scene UUID/revision/장면 digest와
  실제 mesh bytes를 포함한 model fingerprint를 묶는다. 변경/Undo/모델 교체 후 재사용하지 않는다.
- MotionSetup은 시작/목표/옵션과 향후 명시적 속도·가속도를 프로젝트에 저장한다.
  잘못된 관절 이름을 거부하고 로봇 source 변경 시 setup을 함께 초기화한다.
- 탐색 node/edge progress를 계산·렌더 경계로 전달한다. tree 그림은 탐색 기록이며 안전 증명서가 아니다.

## 범위와 자료
Task 4.1 검증: 초기 headless 106 passed (11.11s), setup 저장/이름 검증/모델 교체 보완 후
관련 Scene/Project/RRT 회귀 37 passed (6.05s), Ruff 통과. 실제 FCL 2축 로봇의 장애물 우회,
독립 sphere-box 거리 기준의 dense 경로 대조, 시드 재현, 중간 충돌/닫힌 벽/예산/취소,
새 context/Undo 무효화 및 .rsai setup 복원을 포함한다.

- 초기 시간 궤적은 각 경유점에서 정지하는 joint-linear 5차 time scaling이다.
  Cartesian 직선 접근/후퇴와 파지 제약은 후속 작업 자세/작업 계획 범위이며 여기서 지원한다고 표시하지 않는다.
- S922 속도/가속도는 미확정이다. 제조사 값을 생성하지 않고 사용자 입력·출처를 구분한다.
  Generic의 합성 한계나 사용자 preview 한계는 실제 S922 사양이 아니다.
- [OMPL RRT-Connect 설명](https://ompl.kavrakilab.org/classompl_1_1geometric_1_1RRTConnect.html)
- [Modern Robotics 9장 time scaling](https://hades.mech.northwestern.edu/images/2/25/MR-v2.pdf)
  (공식 공개본 링크만 제공하며 원문 파일을 저장소에 재배포하지 않는다.)
