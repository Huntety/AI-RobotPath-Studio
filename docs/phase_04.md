# Phase 4 경로 계획과 시간 궤적

2026-11-30 사용자 승인. feature/phase-04-motion-planning에서 진행한다.
2026-12-01 Task 4.1~4.4 구현과 로컬 통합·독립 배포 검증 완료(0.4.0).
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
- MotionSetup은 시작/목표/옵션과 명시적 속도·가속도를 프로젝트에 저장한다.
  잘못된 관절 이름을 거부하고 로봇 source 변경 시 setup을 함께 초기화한다.
- 탐색 node/edge progress를 계산·렌더 경계로 전달한다. tree 그림은 탐색 기록이며 안전 증명서가 아니다.

Task 4.1 검증: 초기 headless 106 passed (11.11s), setup 저장/이름 검증/모델 교체 보완 후
관련 Scene/Project/RRT 회귀 37 passed (6.05s), Ruff 통과. 실제 FCL 2축 로봇의 장애물 우회,
독립 sphere-box 거리 기준의 dense 경로 대조, 시드 재현, 중간 충돌/닫힌 벽/예산/취소,
새 context/Undo 무효화 및 .rsai setup 복원을 포함한다.

## Task 4.2 시간 궤적
- JointMotionLimits는 관절 이름별 양의 SI 속도/가속도와 출처를 요구한다.
  모델에 이미 있는 속도 한계를 넘는 입력은 거부하고, Generic 합성 한계를 실제 로봇에 적용하지 않는다.
  실제 로봇의 한계가 없으면 자동 추정하지 않는다. preview 예시 함수는 명시적 선택에만 사용한다.
- 연속 중복 q를 제거하고 각 joint-linear edge를 s(u)=10u³−15u⁴+6u⁵로 시간화한다.
  모든 관절에 같은 s를 사용하므로 기하학적 경로는 원래 검사한 edge와 동일하다.
  경유점의 속도/가속도는 0이며 corner blending/jerk/토크 한계는 지원하지 않는다.
- 최대 ds/du=1.875와 최대 |d²s/du²|=10√3/3에서 duration을 정한다.
  speed_scale은 v에 배율, a에 배율²를 적용해 시간을 일관되게 늘린다.
- 독립 validator는 polynomial extrema를 계산해 속도/가속도를 대조하고,
  context/원본 path digest/저장된 제한값·배율을 확인한 뒤 모든 geometry edge를 새로 검사한다.
  저장되거나 계산된 Trajectory 자체에는 안전/검증 완료 플래그를 부여하지 않는다.
- 정지 경로는 duration 0이다. 샘플/그래프는 예산을 제한하고 구간 밖 시간은 거부한다.
  시간 샘플은 표시용이며 충돌 검증은 시간 샘플 사이를 놓치지 않도록 기하학 edge로 수행한다.

## Task 4.3 GUI
- 경로 / 궤적 탭의 경로·시간 한계·재생 페이지를 제공한다. 시작/목표 또는 유효 IK 후보,
  seed/step/탐색 예산/단축, 관절별 속도/가속도/출처/계획 배율을 설정·저장한다.
- worker progress로 탐색 tree를 표시하고 취소를 지원한다. 완성/실패한 탐색 기록도 표시한다.
  TCP 경로는 FK를 샘플링한 표시용 polyline이며 관절 edge 검증을 대체하지 않는다.
- 생성 후 실제 로봇/환경과 경로·tree 범위를 함께 카메라에 맞춘다. 수동 전체 맞춤도 제공한다.
  큰 이동 경로의 시작/끝이 렌더 창 내부에 들어오는지 native world→display로 대조했다.
- 검증된 시간 궤적만 재생/탐색할 수 있다. 원본 Scene/dirty/Undo와 독립된 FK preview를
  렌더링하며 정지/탭 전환/장면 변경/모델 교체 시 원본 자세를 복원한다.
- 그래프는 관절별 위치/속도/가속도와 한계선을 표시한다. 표시 배속과 계획 속도 배율은 별개다.
- 설정/장면 변경과 stale worker 결과를 폐기한다. 파일에는 입력 설정만 저장하며 이전 결과를 신뢰하지 않는다.
- 관절 수가 다른 모델로 전환할 때도 preview를 중단하고 setup/표를 새 모델로 갱신한다.
- 통합 150 passed (36.957s), 실패/오류/skip 0. 실제 FCL 우회 tree와 2축→6축 모델 전환,
  native 재생/일시정지/원본·Undo 보존, 설정 복원, 취소/결과 폐기, 그래프 표시/닫기를 포함한다.
- Matplotlib 3.11.2의 Qt toolbar에서 deprecated HighDPI attribute 경고가 발생한다.
  그래프 표시/닫기와 수치 검증은 통과하며 공용 Qt/Matplotlib 버전은 변경하지 않는다.

## Task 4.4 최종 통합·배포 검증 (2026-12-01)

- 최종 전체 **151 passed (38.572s)**, 실패/오류/skip 0.
  Ruff check/format/pip check 통과. Matplotlib Qt toolbar deprecation 경고 8건은 알려진 문제다.
- 재생 slider의 마지막 위치 계산을 duration × (value / 10000)으로 정리했다.
  .02 rad의 실제 duration에서 곱셈 후 나눗셈의 반올림으로 끝점을 초과하던 경우를
  재현했고, 정확한 끝점/actor FK/원본 복원을 .2/.02 rad 양쪽에서 대조했다.
- 소스와 Windows 0.4.0은 S922 CAD 상대각/13 robot actors/5객체,
  편집·Undo/Redo·저장/복원·IK·충돌·구간 검사와 경로·시간 궤적 재검증을 통과했다.
  재생 중 Scene/dirty/Undo 보존과 실제 그래프 렌더링/닫기도 검사했다.
- 독립본은 Python/venv/Qt 환경 변수를 제거하고 PATH를 System32로 제한한 외부 cwd에서 실행했다.
  경로는 2개 경유점/0.6796176986초이며, smoke 장면의 base/작업대 접촉은 명시적으로
  허용했다. 일반 실행에서 접촉을 자동으로 허용하지 않는다.
- python-fcl ccd/octomap/octomath DLL과 라이선스를 포함했다. OpenCascade는 포함하지 않는다.
  EXE **25,666,200 bytes**, 배포 폴더 **608,654,226 bytes**.
  SHA256: `3EDFCC5831BF65A0544B2AB37AA35DF085959F221A333D657F901591FA0C63D5`.
- wheel 0.4.0은 소스 import 경로 없는 별도 폴더에서 자원/Generic FK/IK/FCL/.rsai,
  RRT 경로/전체 경로 재검증/시간화/궤적 재검증과 정확한 끝점을 통과했다.
  로봇 CAD는 Git/wheel/.rsai에 재배포하지 않는다.
- 성능: 합성 XY sphere/box 장면(seed 922)에서 계획 554.443ms, 시간화 0.307ms,
  재검증 54.418ms. 55회 반복/41노드/105 edge/2,734 samples, 3개 경유점이며
  정규화 길이 1.4249616 → 1.0519752, 궤적 시간 30.0887684초다.
  현재 PC에서 패키징 중 1회 CPU 측정이며 렌더링/다른 PC 성능을 보장하지 않는다.
- 자동 원격 CI는 Windows 핵심 테스트이고 GUI는 수동 workflow 조건이다.
  로컬 CAD 미포함 공개 CI와 로컬 151개 전체 결과를 구분한다.

## 완료 보고

1. **현재 상태**: Phase 4 Task 4.1~4.4 완료. Phase 5는 사용자 승인 전이다.
2. **구현**: 관절 공간 RRT-Connect/검사한 단축/전체 edge 재검증, 명시적 시간 한계/
   5차 궤적/독립 재검증, 탐색 tree/TCP 경로/취소/재생/관절 그래프를 구현했다.
3. **변경 파일**: core/motion_schema.py, motion_planning.py, trajectory.py,
   gui/motion_panel.py, motion_workbench.py, motion_plots.py 및 관련 3개 테스트 파일을 추가했다.
   scene.py/collision.py/app.py/버전·의존성/검증 도구/문서를 수정했다. 삭제 파일은 없다.
4. **설계**: 같은 Scene/RobotModel/FK/FCL을 공유한다. worker 계산과 context hash로
   오래된 결과를 버리고, 검사한 관절 선형 경로를 유지하는 시간화와 독립 검사를 적용했다.
   화면 재생은 원본 Scene/Undo와 분리한다.
5. **검증·성능**: 전체 151 passed/38.572s, Ruff/format/pip check와 소스/Windows/wheel 통과.
   실제 FCL 우회·수치 extrema·독립 미분·실제 Qt/VTK를 포함한다. 위 성능은 로컬 단일 측정이다.
6. **Git**: feature/phase-04-motion-planning. Task 4.1 5739a81, 4.2 c6e8fa0,
   4.3 a89584a는 각각 Push/원격 확인했다. 최종 SHA는 이 문서를 포함한 Commit과
   v0.4.0으로 식별하며 최종 Push/CI/tag 결과는 완료 답변과 PR #6/Actions를 참조한다.
   main에는 대표 README만 직접 갱신하며 코드 병합은 수행하지 않는다.
7. **한계**: S922 제어기 좌표/속도/가속도/충돌 형상은 미보정이다. CAD hull과 사용자 한계는
   명시적 근사/미리보기다. 경유점 정지, Cartesian 직선/jerk/토크 미지원이며 다른 PC/GPU는 미검증이다.
8. **실행**: ../Scripts/python.exe main.py 또는 start_robotstudio.cmd.
   독립본은 dist/RobotStudioAI/RobotStudioAI.exe이며 폴더 전체를 유지한다.
   경로 / 궤적에서 시작/목표 → 경로 → 시간 한계 → 궤적 검증 → 재생 순으로 사용한다.
9. **다음**: 사용자 승인 후 Phase 5의 파지/작업 자세 후보를 구현한다.
   실제 S922 사양·제어기 좌표 보정·검증된 충돌 형상 확보는 별도 과제로 남는다.

## 범위와 공식 자료
- 초기 시간 궤적은 각 경유점에서 정지하는 joint-linear 5차 time scaling이다.
  Cartesian 직선 접근/후퇴와 파지 제약은 후속 작업 자세/작업 계획 범위이며 여기서 지원한다고 표시하지 않는다.
- S922 속도/가속도는 미확정이다. 제조사 값을 생성하지 않고 사용자 입력·출처를 구분한다.
  Generic의 합성 한계나 사용자 preview 한계는 실제 S922 사양이 아니다.
- [OMPL RRT-Connect 설명](https://ompl.kavrakilab.org/classompl_1_1geometric_1_1RRTConnect.html)
- [Modern Robotics 9장 time scaling](https://hades.mech.northwestern.edu/images/2/25/MR-v2.pdf)
  (공식 공개본 링크만 제공하며 원문 파일을 저장소에 재배포하지 않는다.)
