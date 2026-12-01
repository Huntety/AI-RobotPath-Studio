# 개발 상태

기준일: 2026-12-01 (Asia/Seoul)

## Phase 4: Task 4.1~4.4 완료 (0.4.0)
- 사용자 다음 Phase 진행 승인. feature/phase-04-motion-planning에서 진행한다.
- 관절 RRT-Connect/checked shortcut/최종 전체 edge 재검증/예산·취소/context 구현.
- MotionSetup의 시작·목표·옵션을 저장하고 모델 변경 시 초기화한다.
- 초기 headless 106 passed (11.11s), Scene/setup 보완 후 관련 37 passed (6.05s), Ruff 통과.
- 명시적 속도/가속도 한계와 5차 time scaling, extrema/profile/context/모든 edge 재검증 구현.
- 경로·궤적 관련 17 passed (7.95s), Ruff 통과.
- GUI start/goal/tree/취소/시간 한계/재생/관절 그래프 구현. 전체 150 passed (36.957s).
- 재생은 원본 Scene/dirty/Undo를 보존하고 입력 변경/다른 관절 수 모델 전환 때 복원한다.
- 경로/tree/환경 화면 맞춤과 정확한 재생 끝점 보완 후 최종 전체 151 passed (38.572s).
- 실패/오류/skip 0. Ruff check/format/pip check 통과. Matplotlib Qt deprecation 경고 8건.
- Windows 0.4.0: Python/venv/Qt 경로 없는 외부 cwd에서 S922/13 actors/5객체,
  편집/저장·복원/IK/충돌/구간/경로/궤적/원본 보존 재생/관절 그래프 통과.
- wheel 0.4.0: 소스 경로 없는 별도 폴더의 자원/FK/IK/FCL/경로/시간화/재검증/.rsai 통과.
- EXE 25,666,200 bytes, 폴더 608,654,226 bytes. hash/성능/상세는 docs/phase_04.md 참조.
- Task 4.1 5739a81, 4.2 c6e8fa0, 4.3 a89584a Push/원격 확인.
  최종 SHA는 이 문서를 포함한 Commit/v0.4.0으로 식별한다. PR #6은 main 병합 대기다.
- main에는 README만 직접 반영한다. 최종 Push/CI/tag 결과는 완료 보고 및 원격 refs/Actions 참조.
- S922 속도·가속도는 미확정이며 제조사 사양으로 채우지 않는다. Phase 5는 승인 전이다.

## 이전 기록 — Phase 3: Task 3.1~3.4 구현·검증 완료 (0.3.0)
- 사용자 Phase 3 시작 승인. feature/phase-03-kinematics-collision에서 진행한다.
- Jacobian/수치 IK/관절 한계/특이점 핵심 구현, 관련 36 tests 통과(2.37s), Ruff 통과.
- FCL 자기·환경·부착물 충돌/거리/중간 구간 핵심 구현. headless 99 passed (7.25s).
- 허용 쌍/여유거리/근사 선택은 프로젝트에 저장한다. 누락 형상/예산 초과는 통과하지 않는다.
- GUI 목표/IK/현재·구간 검사/시각화·무효화 구현. 전체 124 passed (25.19s), Ruff/pip check 통과.
- CAD 재질별 표면의 내부 충돌 누락을 링크 단위 convex solid로 보완했다.
  재현 테스트 포함 최종 전체 125 passed (25.343s), 실패/오류/skip 0.
- Windows 0.3.0: Python/venv/Qt 경로 없는 외부 cwd에서 S922/13 actors/5객체,
  저장·복원/Undo·Redo/IK 수렴/충돌 complete/구간 complete 통과. FCL DLL/라이선스 포함.
- wheel 0.3.0의 소스 경로 없는 별도 폴더 FK/IK/FCL/구간/프로젝트 검사 통과.
- Windows PyBullet/Coal wheel은 없고 python-fcl 0.7.0.11 설치·거리·pip check는 통과했다.
- 현재 dist/RobotStudioAI는 0.3.0이다. EXE hash/크기/CPU 성능은 docs/phase_03.md 참조.
- Task Commit: 3.1 f7834eb, 3.2 d261b97, 3.3 5fbe033, CAD 보완 9e9eb37 원격 확인.
- 최종 Task 3.4 SHA는 완료 보고 및 v0.3.0 tag로 식별한다. 원격 CI는 PR #5/Actions 참조.
- 상세 알고리즘/한계: docs/phase_03.md. Phase 4는 승인 전이다.

## README 지속 갱신 요청
- 작업 완료마다 대표 README를 현재 상태로 재작성하고 main 첫 화면에도 README만 즉시 반영한다.
- 사용자 명시 승인으로 AGENTS.md에 지속 규칙을 저장했다. 기능 코드의 PR 절차는 유지한다.
- README의 코드/문서 링크는 실제 기능 브랜치를 지정하여 main 미병합 상태에서도 유효하게 한다.

## Phase 2: Task 2.1~2.4 구현·로컬 검증 완료 (0.2.0)
- 사용자 승인 범위: Scene Manager, 작업환경 GUI, 자산/프로젝트, Undo/Redo 및 통합 배포.
- Task 2.1: 검증된 장면/부모 좌표계/100개 이력/revision. Commit 48512f2 Push/원격 확인.
- Task 2.2: mm/m STL·OBJ, hash 자산, .rsai 원자적 저장/엄격한 로드. Commit bbc04ad 원격 확인.
- Task 2.3: Tree/속성/3D 선택·이동·회전, 생성/복제/삭제/표시, worker 입출력.
  로봇 관절/Base/Tool 및 카메라 복원. Commit c4a2bb2 Push/원격 확인.
- Task 2.4: 전체 100 passed (18.180s), Ruff check/format/pip check 통과.
- 실제 VTK 마우스 drag, S922/Generic 전환, 원본 STL/OBJ 삭제 후 복원,
  잘못된 프로젝트의 기존 장면 보존, 미저장 취소/버리기를 포함한다.
- 소스 GUI smoke: S922 13 actors/5개 환경 객체, 편집·Undo/Redo·파일 저장/복원 통과.
- wheel 0.2.0: 소스 경로 없는 별도 폴더의 패키지 자원/Generic FK 검사 통과.
- Windows 0.2.0: Python/venv/Qt 경로 없는 외부 cwd에서 S922/5객체/편집/Undo·Redo/
  프로젝트 복원 통과. 폴더 합계 599,959,809 bytes. 상세 EXE hash는 docs/phase_02.md 참조.
- 성능: 100객체/100회 CPU 평균 world transforms 2.019ms, 검증된 편집 5.511ms.
  현재 PC 측정이며 렌더링을 포함하지 않는다. 대규모 장면 성능을 보장하지 않는다.
- 지정 공용 Python은 현재 3.12.10이다. 새 가상환경/기존 앱 코드 재사용 없음.
- 브랜치 feature/phase-02-scene-editor. 최종 Windows/Commit/Push/tag/CI 결과는
  docs/phase_02.md 및 해당 원격 Git refs/Actions를 기준으로 한다.
- S922 제어기 영점/양의 방향/한계/동역학/충돌 형상은 미확정이다.
- Phase 3 IK/충돌 검사는 아직 구현하지 않았고 별도 사용자 승인 후 진행한다.

## 이전 기록: 공식 S922 CAD 적용 (0.1.1)
- 사용자 추가 요청에 따라 Phase 1 보완 작업으로 구현했다. Phase 2는 시작하지 않았다.
- 공식 STEP V3.0 2024-04-29의 S922-1~7을 새로 분석/변환했다. 기존 앱 자료는 재사용하지 않았다.
- 7개 강체/13재질/199,329 삼각형, 원래 CAD 조립 자세와 면 색상을 보존했다.
- 6개 이웃 부품의 공통 원통 면에서 회전 직선을 추출하고 도면 425/395mm와 대조했다.
- CAD 상대각 전용 manifest를 추가했다. 속도/effort/동역학/충돌 값을 임의로 채우지 않는다.
- Generic↔S922 비동기 모델 전환, 미보정 표시, source/frozen 로컬 모델 검색을 구현했다.
- 테스트: 60 passed (10.83s), Ruff/pip check 통과. 실제 S922 재조립/6관절/모델 전환 포함.
- wheel 0.1.1을 별도 폴더에서 검사했다. CAD 없는 배포는 Generic으로 실행한다.
- Windows 0.1.1도 Python/venv 경로 없는 외부 cwd에서 S922/13 actors/관절/FK/VTK 실행 통과.
- EXE SHA256: C40A473A85B8CC49E1A0F7441847D84E39E8B6C04150A81340AB7E2AC5E4D124.
- 로컬 CAD는 models/hitbot_s922, 원본은 .cache/s922-source. 두 경로 모두 Git에서 제외한다.
- Windows 번들 및 최종 Git/CI 결과는 완료 보고와 원격 refs/Actions를 기준으로 한다.
- 현재 브랜치: feature/s922-official-cad. 상세 출처/방법/한계는 docs/s922_cad.md 참조.
- 남은 사양: 실제 제어기 영점/양의 방향/플랜지 X-Y 기준, 보정, 속도/가속도/관성/충돌.
- 다음: 제어기 좌표 대조 자료 확보 또는 사용자 확인 후 Phase 2 Scene Manager.

## 이전 Phase 0/1 기록 (2026-11-25)

- 현재 Phase: 1 구현/로컬 검증 완료, Task 1.3 최종 릴리스 기록.
- 기존 상태: 원격 main의 README 초기 Commit e694bb0을 보존하여 시작.
- 로컬 경로: C:/Users/STEC KB/Desktop/260826HDK/Python/test/RobotStudioAI.
- Python: 사용자 지정 상위 공용 환경 ../Scripts/python.exe (3.12.14).
- 사용자 지시에 따라 프로젝트를 Python/test로 이동했다. 기존 test 파일은 변경하지 않는다.
- 완료: 폴더 구조, SI/좌표 규약, immutable Pydantic 계약, transform, 문서/개발 규칙.
- 완료: 의존성 설치, editable 설치, 테스트/CI 구성, 요구 버전 lock.
- Phase 0 Git: 7a9f68d, feature/phase-00-foundation 및 v0.0.1 Push/원격 SHA 확인 완료.
- GitHub Actions: a47b30f의 PR run 45518935366 core success. GUI CI는 수동 조건으로 skipped.
- 완료: 자체 제작 Generic URDF, 시각/충돌 형상 분리, 제한/트리 검사, FK 인터페이스.
- Task 1.1: 17a897c Push/원격 SHA 확인 완료.
- Task 1.2: a47b30f Push/원격 SHA 확인 완료.
- 완료: PySide6/VTK GUI, 6관절 슬라이더/수치 입력, 제한, 링크 선택, TCP/좌표축,
  Tool 오프셋, 비동기 URDF/STL/OBJ 로딩, 실패 시 기존 모델 보존.
- 완료: 최종 0.1.0 Windows onedir/wheel 및 독립 실행 검사.
- Phase 1의 기능 구현 미완료 항목 없음 (Generic 검증 범위). S922 실사양은 후속 자료 필요.
- 릴리스: v0.1.0. 최종 Commit 식별자는 Git 이력과 tag를 기준으로 하며,
  최종 Push/tag/CI 확인 결과는 세션 완료 보고 및 GitHub refs/Actions를 참조한다.
- 실제 테스트 결과: 공용 환경 pytest 43 passed (11.26s), Ruff 및 pip check 통과.
- FK 검증: 해석적 4자세, seed 922의 100개 임의 자세와 독립 expm 기준 비교(2e-12 허용),
  base/tool 합성, 직동/연속/고정/분기 관절, 제한 위반/비정상 URDF/mesh 참조 거부.
- 성능: 이 PC 1000 FK 0.201744s, 평균 0.202ms (보장 수치 아님).
- GUI 검증: 7 tests 통과. core 36개와 누적 43 tests. 실제 VTK OpenGL 렌더/스크린샷 확인.
- 배포 검증: wheel 0.1.0을 소스 경로 없는 별도 폴더에서 로딩/FK 확인.
  최종 Windows 0.1.0 번들의 Python PATH 없는 외부 cwd 실행/관절/FK/VTK 검증 통과.
  10 visual actors, vtkGenericOpenGLRenderWindow. 로컬 번들 593,645,445 bytes.
- 카메라 맞춤 회귀를 발견하여 camera_set 처리로 수정 후 GUI 테스트 재통과.
- 다음: Phase 1 결과 보고 후 사용자 확인을 받아 Phase 2 Scene Manager부터 진행한다.
- 당시 문제: S922 검증 사양 없음. Generic 모델을 별도로 사용했다.
- 환경: PyBullet Windows cp312 wheel 없음; Phase 1 필수 의존성에서 제외. docs/environment.md 참조.
- 사용자 지시: 기존 로봇 프로그램 코드를 재사용하지 않고 신규 구현. 공용 환경만 사용.
