# RobotStudio AI

**Windows 산업용 로봇 OLP 개발 플랫폼 · 0.4.0 · Phase 4 완료**

최종 갱신: 2026-12-01 (Asia/Seoul)

HITBOT Z-Arm S922의 공식 CAD와 작업환경에서 관절 자세, 충돌, 장애물 회피 경로와
속도·가속도 한계 내 시간 궤적을 계산하고 3D로 미리보기 하는 프로그램입니다.
실제 로봇 접속·구동과 제조사 실행 코드 출력은 아직 구현하지 않았습니다.

> S922는 CAD 조립 자세 기준 상대각 모델입니다. 실제 제어기 영점·방향·관절 한계와
> 속도·가속도는 미확정입니다. 사용자 미리보기 한계는 제조사 사양이 아닙니다.

## 최신 소스와 진행 상태

최신 소스는 [feature/phase-04-motion-planning](https://github.com/Huntety/AI-RobotPath-Studio/tree/feature/phase-04-motion-planning),
검토는 [PR #6](https://github.com/Huntety/AI-RobotPath-Studio/pull/6)에서 관리합니다.
main에는 최신 README만 직접 반영하며 기능 코드는 아직 병합하지 않았습니다.
문서 링크도 실제 기능 브랜치를 가리킵니다.

```powershell
git clone --branch feature/phase-04-motion-planning https://github.com/Huntety/AI-RobotPath-Studio.git
```

| 단계 | 내용 | 상태 |
|---|---|---|
| Phase 0 | 환경·데이터 계약·좌표계·Git/CI | 완료 |
| Phase 1 | URDF·FK·관절/TCP GUI·공식 S922 CAD | 완료 |
| Phase 2 | 작업환경·3D 편집·프로젝트·Undo/Redo | 완료 |
| Phase 3 | IK·Jacobian·특이점·충돌/거리·구간 검사 | 완료, 0.3.0 |
| Phase 4 | RRT-Connect·경로 단축·시간 궤적·재검증·재생 | **완료, 0.4.0** |
| Phase 5 | 파지/작업 자세 후보 | 사용자 승인 대기 |
| Phase 6 | Pick & Place·작업 시뮬레이션 | 예정 |
| Phase 7~9 | 제조사 변환·LLM 작업 명세·MVP 검증 | 예정 |

## 현재 기능

- **경로 계획**: 관절 공간 RRT-Connect, 검사한 shortcut, 최종 모든 구간의 새 충돌 검사.
  시드, 탐색 예산, 취소와 탐색 tree/TCP 경로 표시를 지원합니다.
- **시간 궤적**: 명시적 관절별 속도·가속도·출처와 계획 배율을 적용합니다.
  관절 선형 경로를 유지하는 5차 시간 보간 후 extrema와 전체 경로를 재검증합니다.
- **미리보기**: 재생·일시정지·정지·시간 탐색, q/dq/ddq 표와 관절별 그래프,
  경로·tree·작업환경 화면 맞춤. 재생은 원본 Scene/dirty/Undo를 보존합니다.
- **기구학**: Generic URDF/공식 S922 CAD 전환, FK, Base/Tool/TCP,
  World 목표의 bounded 수치 IK와 충돌 후보 필터, Jacobian/SVD 진단.
- **형상 검사**: 자기·환경·부착물 충돌, 최소 거리/접점/최근접 선, 사용자 허용 쌍,
  관절 선형 구간의 보수적 이동량 검사. 누락 형상·예산 초과는 통과시키지 않습니다.
- **작업환경**: 상자·원통·구·좌표계, STL/OBJ(mm/m), 부모 계층과 3D 이동/회전,
  복제·삭제·Undo/Redo, 비동기 .rsai 저장/불러오기.
- **입력과 결과**: 시작/목표·계획 옵션·시간 한계는 저장합니다. 장면·모델·TCP·설정 변경 시
  이전 결과를 폐기하며 불러온 프로젝트도 경로를 다시 계산·검증합니다.

## 실행과 사용 순서

Windows/Python 3.12와 OpenGL 지원 데스크톱이 필요합니다. ROS는 필수가 아닙니다.
현재 작업 PC는 Python/test/RobotStudioAI와 기존 상위 공용 가상환경을 사용합니다.

```powershell
..\Scripts\python.exe -m pip install -r requirements.txt
..\Scripts\python.exe main.py
```

start_robotstudio.cmd를 더블클릭해도 됩니다.

1. 로봇/작업환경을 준비하고 **IK / 충돌**에서 검사 설정과 형상 상태를 확인합니다.
2. **경로 / 궤적 → 경로**에서 현재 관절 또는 IK 후보를 시작/목표로 지정합니다.
3. 옵션을 적용하고 경로를 생성합니다. 탐색 tree와 TCP 경로를 확인합니다.
4. **시간 한계**에 관절별 속도·가속도·출처를 입력합니다. 미리보기 예시는 명시적으로 선택합니다.
5. 시간 궤적을 생성하고 재검증 통과 후 **재생**에서 탐색·그래프를 확인합니다.
6. **정지·원본 복원**으로 편집 자세로 돌아갑니다. Ctrl+S/Ctrl+O로 입력 설정을 저장/복원합니다.

S922는 검증된 collision geometry가 없어 기본 검사가 불완전합니다.
CAD 외형 근사를 사용하려면 명시적으로 선택·적용해야 합니다.
작업대와 로봇 Base의 접촉은 자동 허용하지 않으며 허용 쌍은 사용자가 지정합니다.

## 검증 결과

2026-12-01 현재 PC에서 수행한 결과입니다.

| 검증 | 결과 |
|---|---|
| 전체 pytest | **151 passed**, 38.572초, 실패/오류/skip 0 |
| 경로/시간 | 실제 FCL 장애물 우회, 독립 dense 거리 대조, 시드/예산/취소, 단축·전체 구간, extrema/독립 미분/위조 시간 거부 |
| 실제 Qt/VTK | 재생·원본/Undo 보존, 취소·stale 결과 폐기, 2축→6축 전환, 화면 내 경로 양 끝점·정확한 재생 끝점·그래프 |
| Ruff / 의존성 | check·format·pip check 통과 |
| wheel 0.4.0 | 소스 경로 없는 별도 폴더의 자원/FK/IK/FCL/경로/시간 궤적/.rsai 검사 통과 |
| Windows 0.4.0 | Python PATH 없는 외부 cwd의 S922/5객체/저장·복원/IK/충돌/경로/궤적/원본 보존/그래프 통과 |

Matplotlib 3.11.2 Qt toolbar의 HighDPI deprecation 경고 8건이 있습니다.
그래프 렌더링/닫기는 통과했으며 공용 환경의 Qt/Matplotlib 버전은 유지했습니다.

현재 PC의 합성 XY 장애물 장면(seed 922) CPU 측정:
RRT 계획 **554.44ms**, 시간화 **0.31ms**, 궤적 재검증 **54.42ms**.
55회 반복/41노드/105 edge 검사/2,734 collision sample로 3개 경유점을 얻었고,
정규화 길이는 1.42496 → 1.05198입니다. 패키징 중 1회 측정이며 렌더링을 제외합니다.

원격 자동 Windows 핵심 CI는 [PR #6 검사](https://github.com/Huntety/AI-RobotPath-Studio/pull/6/checks)에서 확인합니다.
GUI CI는 수동 실행 조건입니다. 위 전체 GUI/CAD 검증은 로컬 데스크톱 결과이며,
공개 CI는 재배포하지 않는 CAD 자산 테스트를 건너뜁니다.

```powershell
..\Scripts\python.exe -m pytest
..\Scripts\python.exe -m ruff check .
..\Scripts\python.exe main.py --smoke-test --screenshot artifacts\ui.png --report artifacts\smoke.json
```

## Windows 독립 실행 파일과 빌드

현재 로컬 독립본은 **dist/RobotStudioAI/RobotStudioAI.exe (0.4.0)**입니다.
Python 설치 없이 실행하며 _internal/models를 포함한 **RobotStudioAI 폴더 전체**가 필요합니다.
실행 파일과 빌드 출력은 GitHub에 업로드하지 않습니다.

```powershell
..\Scripts\python.exe -m pip install -e ".[bundle]"
.\build_windows.ps1
..\Scripts\python.exe tools\verify_bundle.py
..\Scripts\python.exe -m build --wheel --no-isolation
..\Scripts\python.exe tools\verify_wheel.py
```

GUI는 PySide6/PyVista/VTK, 수치는 NumPy/SciPy, 충돌은 python-fcl 0.7.0.11,
관절 그래프는 Matplotlib을 사용합니다. 동역학은 구현하지 않았습니다.

## S922 CAD 준비와 한계

현재 작업 PC에는 공식 V3.0(2024-04-29) STEP 기반 7개 강체/13재질이 준비되어 있습니다.
새 환경에서는 다음 명령으로 준비합니다. CAD가 없으면 Generic으로 시작합니다.

```powershell
..\Scripts\python.exe -m pip install -e ".[cad]"
..\Scripts\python.exe tools\prepare_s922.py
```

제조사 원본/파생 메시는 권한 확인 전까지 로컬 models와 .cache에만 보관합니다.
Git/wheel/.rsai에는 로봇 CAD를 내장하지 않으며 다른 PC에도 모델을 별도로 준비해야 합니다.
OpenCascade는 변환용이며 GUI 실행 파일에는 포함하지 않습니다.

- CAD 상대각 ±180°는 실제 제어기 한계가 아닙니다. 영점/방향/한계/동역학은 미보정입니다.
- 명시적 CAD 외형 충돌은 링크 단위 convex hull이며 오목 영역/구멍에서 과검출할 수 있습니다.
  이웃 링크/같은 강체/부착 host/사용자 허용 쌍은 검사에서 제외하고 보고합니다.
- IK/RRT 실패는 도달 불가/경로 부재를 증명하지 않습니다. 입력·예산 내 계산 결과입니다.
- 시간 궤적은 매 경유점에서 정지합니다. Cartesian 직선/연속 corner blending/jerk/토크 한계는 미지원입니다.
  화면 재생과 보수적 형상 검사는 실제 장비 안전 검증을 대신하지 않습니다.
- 최대 1,000객체/100계층/100 Undo입니다. 다른 Windows/GPU와 대규모 장면은 미검증입니다.
- 파지·자동 작업·LLM·제조사 코드 출력·실제 장비 연결은 후속 범위입니다.

## 문서와 다음 작업

- [Phase 4 설계·검증·완료 보고](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/phase_04.md)
- [사용법](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/user_manual.md)
- [개발 상태](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/development_status.md) · [로드맵](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/roadmap.md)
- [설계](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/architecture.md) · [좌표 규약](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/coordinate_conventions.md)
- [알려진 문제](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/known_issues.md) · [환경](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/environment.md)
- [S922 CAD 출처·보정 한계](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/docs/s922_cad.md) · [개발 규칙](https://github.com/Huntety/AI-RobotPath-Studio/blob/feature/phase-04-motion-planning/AGENTS.md)

Phase 4 구현과 로컬 배포 검증을 완료했습니다. 다음은 사용자 승인 후 Phase 5 파지/작업 자세 후보입니다.
작업 완료마다 README를 현재 상태로 다시 작성하고 main README도 갱신합니다.
