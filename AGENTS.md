# RobotStudio AI 개발 규칙

## 목적과 범위
자연어 작업 명세 → 자세 후보 → IK → 충돌 검사 → 관절 공간 경로 → 시간 궤적 →
시뮬레이션 → 제조사 변환 → 제어기 경로 재검증 → 코드 출력의 OLP 플랫폼이다.
Windows/Python 3.12, PySide6, PyVista/VTK를 기본으로 한다. ROS는 필수가 아니다.
사용자 지정 작업 경로는 Python/test/RobotStudioAI이며 상위 공용 가상환경
`../Scripts/python.exe`를 사용한다. 2026-11-27 실측 Python 3.12.10이며 추가 가상환경을 만들지 않는다.
공용 환경의 기존 패키지는 불필요하게 변경하지 않는다.
사용자 요청: 기존 robot_path_desktop, robot_path_studio 및 HITBOT 웹 스튜디오의 코드를
재사용하지 않고 완전히 새로 구현한다. 기존 프로젝트는 수정하지 않는다.
2026-11-26 사용자가 Phase 2 시작을 승인했다. Scene Manager, 객체 편집, 저장/불러오기,
Undo/Redo와 통합 검증까지 진행한다. Phase 3은 별도 사용자 확인 후 진행한다.
2026-11-27 사용자가 Phase 3 시작을 승인했다. Jacobian/수치 IK/특이점·한계 진단,
자기·환경·부착물 충돌/거리/중간 구간 검사, GUI 및 배포 검증까지 진행한다.
Phase 4 경로 계획은 별도 사용자 확인 후 진행한다.
2026-11-30 사용자가 다음 Phase 진행을 승인했다. Phase 4 RRT-Connect/경로 단축,
시작·목표/시간 궤적/재검증/시각화·재생 및 배포 검증까지 진행한다.
S922 속도/가속도는 임의 제조사 값으로 채우지 않고 명시적 사용자 미리보기 한계를 구분한다.
Phase 5 작업 자세/파지 계획은 별도 사용자 확인 후 진행한다.
2026-11-26 추가 요청: 공식 S922 CAD를 찾아 적용한다. CAD 원본/변환 메시를 로컬 models/에
보관하고 재배포 권한이 확인되기 전 GitHub에 업로드하지 않는다. 기존 앱 코드는 재사용하지 않는다.
CAD 기준 상대각과 실제 제어기 영점/한계를 구분하고 미보정 상태를 GUI와 문서에 표시한다.
실제 로봇 접속·구동 기능을 구현하지 않는다.

## 세션 시작
AGENTS.md, README.md, docs/development_status.md, docs/architecture.md,
docs/known_issues.md를 읽고 git status, 현재 브랜치, 최근 이력과 기존 테스트 결과를 확인한다.
기존 구현을 재사용하고 사용자 변경사항을 보존한다.

## 설계와 정확성
- GUI와 핵심 계산을 분리하고 실제 필요한 인터페이스부터 구현한다.
- RobotModel, KinematicsSolver와 추후 CollisionChecker, MotionPlanner,
  TrajectoryPlanner, GraspPlanner, TaskPlanner, SimulationEngine, LLMProvider,
  PostProcessor는 교체 가능한 경계를 유지한다. 빈 구현을 완료 기능처럼 만들지 않는다.
- 내부 m/rad/s/kg, quaternion xyzw, 열벡터 T_parent_child 규약을 지킨다.
- LLM은 작업 명세만 만들며 좌표·관절·경로·실행 코드를 직접 생성하지 않는다.
- 제조사 사양과 명령을 추정하지 않는다. Generic 모델은 S922와 명확히 구분한다.
- 미검증 경로는 실행 코드로 출력하지 않는다. 장면·모델·TCP 변경은 이전 검증을 무효화한다.
- 타입, docstring, 예외 처리와 logging을 사용한다. 긴 계산은 GUI 스레드 밖에서 처리한다.

## 작업 완료 절차 (매 세션 지속 적용)
설계 → 구현 → 관련 단위/통합/회귀 테스트 → 수정·재검증 → 문서 갱신 → diff 검토 →
민감정보 점검 → Git Commit → GitHub Push → 원격 SHA 확인 → 보고.
각 독립 Task 완료 시 자동 Commit 및 Push한다. Phase 종료까지 미루지 않는다.
README, CHANGELOG, docs/development_status.md와 관련 설계·알려진 문제를 갱신한다.
2026-11-27 사용자 지속 지시: 각 작업 완료 때 저장소 루트 README.md를 현재 기능/완료·미완료
Phase/실행법/검증/한계/다음 작업 중심으로 새로 정리한다. 단순 누적 변경 로그로 대체하지 않는다.
사용자가 main 첫 화면도 즉시 갱신하도록 명시 승인했다. 기능 브랜치와 main의 README를 함께
갱신하며 main에는 README만 직접 반영한다. 기능 코드는 기존 브랜치/PR 절차를 유지한다.
main에 코드가 미병합이면 README의 소스/문서 링크는 실제 기능 브랜치를 가리키게 한다.
기존 README blob SHA를 확인하여 동시 변경을 보존하고, 게시 후 내용/원격 SHA를 재확인한다.
실패 테스트나 미구현 기능을 완료로 보고하지 않는다. 빈 Commit을 만들지 않는다.
사용자와 무관한 기존 변경사항을 stage/commit하지 않는다.

## Git 및 보안
- origin: https://github.com/Huntety/AI-RobotPath-Studio.git
- feature/*, fix/*, refactor/*, docs/*에서 작업하고 Conventional Commits를 사용한다.
- main은 검증된 상태만 반영한다. develop은 통합용이다. 보호/승인 규칙을 우회하지 않는다.
- Phase 0 v0.0.1, Phase 1 v0.1.0, 이후 v0.2.0 … v0.9.0,
  MVP 검증 완료 v1.0.0. 완료 Phase의 tag도 Push 후 원격 확인한다.
- 사용자 승인 없는 force push, hard reset, 이력 재작성, 브랜치/tag 삭제를 금지한다.
- API key, token, .env, 인증서, venv/cache/log, 대용량 생성물,
  권한 미확인 SDK/CAD/매뉴얼 및 회사·고객 장면을 업로드하지 않는다.
- 인증·네트워크 등 외부 제약 시 로컬 Commit을 보존하고 업로드 상태를 별도 보고한다.
- 새 저장소 생성·권한 변경·실제 제어·데이터 손실 작업은 사용자 확인이 필요하다.

## 보고
현재 Phase/Task, 완료·미완료, 구현 내용, 변경 파일, 설계, 실제 테스트·성능,
브랜치/SHA/메시지/Push/원격/tag/CI, 한계, 실행법, 다음 작업을 보고한다.
