# RobotStudio AI

**Windows 산업용 로봇 OLP 개발 플랫폼 · 개발 버전 0.4.0 · Phase 4 GUI 완료·독립 배포 검증 중**

최종 갱신: 2026-12-01 (Asia/Seoul)

HITBOT Z-Arm S922의 공식 CAD를 표시하고, 작업환경을 구성하며,
목표 TCP의 관절 자세와 로봇·환경·부착물의 충돌을 검사하는 프로그램입니다.
RRT-Connect 장애물 회피 경로와 검사된 shortcut을 핵심 API로 추가했습니다.
속도·가속도 한계 내 5차 시간 궤적과 재검증도 핵심 API에 연결했습니다.
시작/목표, 탐색 tree/TCP 경로, 시간 재생과 관절 그래프 GUI를 연결했습니다.
현재 dist 실행 파일은 이전 Phase 3의 0.3.0이며 새 독립 배포본을 검증 중입니다.

> S922는 CAD 조립 자세 기준 상대각 모델입니다. 제어기 영점·방향·실제 관절 한계는
> 미보정이며, 실제 로봇 연결·구동 기능은 없습니다.

## 소스와 완료 단계

실행 가능한 최신 소스는 [feature/phase-04-motion-planning](https://github.com/Huntety/AI-RobotPath-Studio/tree/feature/phase-04-motion-planning)에 있습니다.
[Phase 3 PR #5](https://github.com/Huntety/AI-RobotPath-Studio/pull/5)는 병합 대기입니다.
기본 브랜치 main에는 최신 README를 게시하고, 기능 코드는 별도 브랜치/PR로 관리합니다.

```powershell
git clone --branch feature/phase-04-motion-planning https://github.com/Huntety/AI-RobotPath-Studio.git
```

| 단계 | 내용 | 상태 |
|---|---|---|
| Phase 0 | 환경·데이터 계약·단위/좌표계·Git/CI | 완료 |
| Phase 1 | URDF·FK·관절/TCP GUI·공식 S922 CAD | 완료 |
| Phase 2 | 작업환경 객체·3D 편집·프로젝트·Undo/Redo | 완료 |
| Phase 3 | IK·Jacobian·특이점·충돌/거리·중간 구간·GUI | **완료, 0.3.0** |
| Phase 4 | 장애물 회피 경로·가감속 궤적·재검증 | 사용자 승인, 경로·시간 궤적·GUI 완료, 독립 배포 검증 중 |
| Phase 5~6 | 파지·Pick & Place·시뮬레이션 | 예정 |
| Phase 7~9 | 제조사 변환·LLM 작업 명세·MVP 검증 | 예정 |

## 현재 기능

- **Phase 4 핵심**: 관절 공간 RRT-Connect, 모든 edge 충돌 검사, 단축 후 전체 경로 재검증,
  start/goal/옵션 저장, 입력 context와 예산/취소를 지원합니다.
  [Phase 4 진행 보고](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/phase_04.md)를 참고하세요.

- **로봇과 좌표계**: Generic URDF와 공식 S922 CAD 전환, 6관절 수치/슬라이더,
  FK, Base/Tool/TCP, 위치·RPY·quaternion·변환행렬, TCP 오프셋.
- **작업환경**: 상자·원통·구·좌표계, STL/OBJ(mm/m 지정), 부모 계층,
  위치·자세·크기·질량·색·표시/충돌/작업 대상 속성, 3D 선택·이동·회전.
- **편집과 저장**: 복제·삭제·Undo/Redo, 변경 revision, 비동기 입출력.
  .rsai 프로젝트에 사용자 메시와 로봇 관절/Base/TCP/카메라/검사 설정을 보관합니다.
- **기구학**: World 목표 TCP의 관절 한계 내 수치 IK, geometric Jacobian,
  위치/회전 오차, SVD rank/condition 진단, 충돌·여유거리 후보 필터와 후보 적용.
- **형상 검사**: 로봇 자기·환경·Tool/Base 부착물 충돌, 최소 거리/침투/접점,
  빨간 위반 윤곽과 접점, 노란 최근접 선, 사용자 허용 충돌 쌍.
- **중간 구간**: 기억한 시작 q에서 현재 q까지 관절 선형 보간을 검사합니다.
  형상의 점 이동량 상한을 여유거리에 추가하고 누락 형상·샘플 예산 초과는 통과시키지 않습니다.
- **결과 무효화**: 장면·관절·TCP·검사 설정이 바뀌면 이전 분석을 지우고,
  계산 중 입력이 바뀐 worker 결과도 버립니다.

## 실행

Windows와 Python 3.12를 사용합니다. ROS는 필요하지 않습니다.
현재 작업 PC는 Python/test/RobotStudioAI와 기존 상위 공용 가상환경을 사용하며
추가 가상환경은 만들지 않습니다. 프로젝트 폴더에서 실행합니다.

```powershell
..\Scripts\python.exe -m pip install -r requirements.txt
..\Scripts\python.exe main.py
```

start_robotstudio.cmd를 더블클릭해도 됩니다.
GUI는 PySide6/PyVista/VTK, 수치 계산은 NumPy/SciPy, 충돌은 python-fcl 0.7.0.11입니다.
지정 Windows Python 3.12에서 PyBullet wheel을 찾지 못해 FCL을 적용했습니다.
동역학은 아직 구현하지 않았습니다.

### 빠른 사용 순서

1. **예제 환경**을 누르고 객체를 선택해 속성 또는 마우스로 편집합니다.
2. **Ctrl+S / Ctrl+O**로 프로젝트를 저장하고 다시 엽니다. 원본 STL/OBJ 없이도 복원합니다.
3. **IK / 충돌** 탭에서 현재 TCP/선택 객체를 가져오거나 World 목표를 직접 입력합니다.
4. **IK 계산 → 후보 자세 적용**을 누릅니다. 충돌 필터를 끈 계산은 충돌 미검사로 표시합니다.
5. 패널을 아래로 스크롤해 여유거리와 근사 옵션을 정하고 **검사 설정 적용 → 현재 자세 검사**를 누릅니다.
6. **시작 자세 기억 → 관절 이동 → 구간 검사**로 중간 구간을 확인합니다.
7. 설계상 허용하는 접촉만 두 대상을 선택해 **허용 쌍 추가**로 지정합니다.

S922는 검증된 collision geometry가 없어 기본 검사는 불완전입니다.
CAD 외형 근사를 사용하려면 옵션을 명시적으로 선택하고 적용해야 합니다.
예제 작업대와 로봇 Base의 접촉도 자동 허용하지 않습니다.

## Windows 독립 실행 파일과 빌드

로컬 배포본: **dist/RobotStudioAI/RobotStudioAI.exe**.
Python 설치 없이 실행하며 _internal과 models를 포함한 **RobotStudioAI 폴더 전체**가 필요합니다.
실행 파일/빌드 출력은 GitHub에 업로드하지 않습니다.

```powershell
..\Scripts\python.exe -m pip install -e ".[bundle]"
.\build_windows.ps1
..\Scripts\python.exe tools\verify_bundle.py
```

wheel 빌드:

```powershell
..\Scripts\python.exe -m build --wheel --no-isolation
..\Scripts\python.exe tools\verify_wheel.py
```

## 검증 결과

Task 4.3: 전체 **150 passed (36.957초)**, 실패/오류/skip 0, Ruff/pip check 통과.
실제 GUI 재생/원본·Undo 보존/설정 복원/취소/입력 변경/2축→6축 모델 전환을 포함합니다.
속도/가속도 extrema·독립 미분·조작된 시간/잘못된 경로/변경 입력·S922 preview도 검증했습니다.
실제 FCL 장애물 우회/시드/모든 구간/예산·취소/저장·무효화 검증을 포함합니다.
아래 전체/배포 결과는 이전 Phase 3의 기록입니다.

| 검증 | 실제 결과 |
|---|---|
| pytest 전체 | **125 passed**, 25.343초, 실패/오류/skip 0 |
| 수치 계산 | Jacobian 중앙 차분·회전 오차 미분·IK 한계/실패·Base/TCP·S922 검증 |
| 실제 FCL | 해석 거리·포함 관계·전체 링크·부착물·얇은 장애물 중간 구간·허용 쌍 검증 |
| CAD 보완 | 재질별 표면을 링크 단위 solid로 합쳐 내부 포함 충돌 누락 방지 |
| 실제 Qt/VTK | IK 후보·접점·구간·프로젝트 복원·변경 무효화·stale worker 검증 |
| Ruff / 의존성 | check·format·pip check 통과 |
| wheel 0.3.0 | 소스 경로 없는 폴더의 자원/FK/IK/FCL/구간/프로젝트 검사 통과 |
| Windows 0.3.0 | Python PATH 없는 외부 cwd에서 S922/5객체/파일 복원/IK/충돌/구간 검사 통과 |

자동 Windows 핵심 CI의 최신 결과는 [PR #5 검사](https://github.com/Huntety/AI-RobotPath-Studio/pull/5/checks)에서 확인합니다.
GUI CI는 수동 실행 조건이며 위 GUI 검증은 로컬 OpenGL 데스크톱에서 수행했습니다.
공개 CI에는 재배포하지 않는 로컬 CAD가 없어 해당 자산 테스트를 건너뜁니다.

현재 PC의 Generic 모델 CPU 측정: Jacobian 100회 평균 0.373ms,
충돌 15 part 쌍 100회 평균 0.447ms, 가까운 초기값의 단일 IK 15.195ms,
4샘플 구간 검사 2.150ms입니다. 렌더링을 제외하며 다른 PC의 성능을 보장하지 않습니다.

```powershell
..\Scripts\python.exe -m pytest
..\Scripts\python.exe -m ruff check .
..\Scripts\python.exe main.py --smoke-test --screenshot artifacts\ui.png --report artifacts\smoke.json
```

## S922 CAD 준비와 한계

현재 작업 PC에는 공식 V3.0(2024-04-29) STEP 기반 7개 강체/13재질이 준비되어 있습니다.
새 환경에서는 다음 명령으로 준비합니다. CAD가 없으면 Generic으로 시작합니다.

```powershell
..\Scripts\python.exe -m pip install -e ".[cad]"
..\Scripts\python.exe tools\prepare_s922.py
```

제조사 원본/파생 메시는 재배포 권한이 확인되기 전까지 로컬 models와 .cache에만 보관합니다.
저장소/wheel/.rsai에는 로봇 CAD를 내장하지 않습니다. 다른 PC에도 같은 모델을 별도로 준비해야 합니다.
OpenCascade는 변환용이며 GUI 실행 파일에는 포함하지 않습니다.

- S922 제어기 영점·방향·관절 한계·속도·가속도·질량/관성은 미확정입니다.
  CAD 상대각 ±180°는 실제 제어기 한계가 아닙니다.
- 메시 충돌은 보수적 convex hull입니다. 오목 영역/구멍이 막혀 과검출할 수 있습니다.
  CAD 재질 조각은 링크 단위 solid로 합치며 별도 검증된 충돌 모델을 대신하지 않습니다.
- 이웃 링크/같은 강체/부착 host와 사용자 허용 쌍은 제외하고 그 쌍을 보고합니다.
  구간 검사는 관절 선형 보간의 보수적 이동량 검사이며 native CCD나 실제 장비 안전 인증이 아닙니다.
- IK는 다중 초기값의 local optimizer입니다. 실패가 도달 불가를 증명하지 않습니다.
  rank/condition은 0.25m 특성 길이로 가중한 6D Jacobian 진단입니다.
- 최대 1,000객체/100계층/100 Undo, 25,000 part 쌍/기본 3,000 구간 sample입니다.
  OBJ 재질은 가져오지 않으며 로봇 모델 전환은 Undo 이력을 초기화합니다.
- 경로·시간 궤적·재생 GUI를 구현했습니다. 동역학·파지·자동 작업·LLM·제조사 코드 출력·장비 연결은 미구현입니다.
  다른 Windows/GPU의 배포본 실행도 별도 확인이 필요합니다.

## 문서와 다음 작업

문서 링크는 현재 기능 브랜치의 실제 파일을 가리킵니다.

- [Phase 3 구현·검증 보고](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/phase_03.md)
- [사용법](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/user_manual.md)
- [개발 상태](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/development_status.md) · [로드맵](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/roadmap.md)
- [설계](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/architecture.md) · [좌표 규약](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/coordinate_conventions.md)
- [알려진 문제](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/known_issues.md) · [환경](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/environment.md)
- [S922 CAD 출처·보정 한계](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/s922_cad.md) · [개발 규칙](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/AGENTS.md)

Phase 4를 승인받아 진행 중입니다. 다음은 Windows/wheel 0.4.0 독립 배포와 최종 CI·태그 검증입니다.
작업 완료마다 README를 현재 상태로 다시 작성하고 main의 README도 즉시 갱신합니다.
비밀정보·회사 장면·제조사 CAD·빌드 산출물은 업로드하지 않습니다.
