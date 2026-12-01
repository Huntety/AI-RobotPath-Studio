# Changelog

## 0.4.0 — Phase 4 (2026-12-01)
- Task 4.4: 전체 151 tests(38.572s), Windows/wheel 0.4.0 독립 검증 통과.
- 경로/tree/환경 전체 화면 맞춤과 재생 슬라이더의 엄격한 시간 끝점을 보완·검증.
- 독립본의 경로/궤적/원본 보존/관절 그래프, wheel의 경로/시간화/재검증 검사 추가.
- Task 4.3: start/goal/IK 후보, tree/TCP 경로, 취소, 시간 한계, 원본 보존 재생과 관절 그래프 GUI.
- 실제 FCL 우회·2축→6축 전환·프로젝트·무효화 포함 전체 150 tests 통과.
- Task 4.2: 명시적 속도/가속도 한계, rest-to-rest 5차 시간 보간, analytic extrema와 전체 경로 재검증.
- 정지/중복 q, 배율/출처/context/profile 결합 및 위조된 시간값 거부. 경로/궤적 17 tests 통과.
- 사용자 승인으로 Phase 4 시작. RRT-Connect, 검사된 shortcut과 전체 경로 재검증.
- start/goal/옵션 저장, scene/model context, 예산/취소 및 모델 교체 setup 초기화.
- 실제 FCL 장애물 우회와 관련 37 tests 통과.

## 0.3.0 — Phase 3 (2026-11-30)
- CAD visual 근사를 링크 단위 solid로 합쳐 재질별 표면 사이의 내부 충돌 누락을 수정.
- 재현 테스트 추가 후 전체 125 tests 통과. Windows DLL/라이선스 포함 독립 배포 검증 통과.
- Windows 0.3.0의 Python PATH 없는 외부 cwd에서 S922/프로젝트/IK/충돌/구간 검사 통과.
- wheel 0.3.0의 별도 폴더 자원/FK/IK/FCL/구간/프로젝트 검증 통과.
- Task 3.3: World TCP 목표/IK 후보 적용, 현재 자세/관절 구간 검사 GUI, 접점·근접 선·위반 윤곽.
- 검사 정책/허용 쌍 편집·복원, stale worker 결과 폐기. 전체 124 tests/Ruff/pip check 통과.
- Task 3.2: FCL 자기/환경/부착물 충돌·거리·접점, 허용/자동 제외 쌍과 저장 정책.
- 보수적 점 이동량 envelope를 사용하는 관절 구간 검사, 누락 형상/예산 초과 통과 금지.
- 메시 convex hull/CAD 외형 명시적 근사. 전체 headless 핵심 99 passed.
- Task 3.1: World geometric Jacobian, bounded 다중 초기값 IK, SO(3) 자세 미분, SVD 특이점 진단.
- Jacobian/IK 및 기존 로봇 테스트 36 passed. 사용자 승인으로 Phase 3 시작, Phase 4는 대기.

## Unreleased — 문서 운영
- 사용자 요청으로 작업 완료마다 대표 README를 현재 상태로 재작성하고 main README도 즉시 갱신.
- 기능 코드 병합과 문서 게시를 구분하고 지속 규칙/검증 결과/실행법/로드맵을 정리.

## 0.2.0 — Phase 2 (2026-11-27)
- Task 2.4: 전체 100 tests, S922 GUI 편집/Undo/Redo/프로젝트 복원 smoke 통과.
- Windows 번들의 Python PATH 없는 외부 cwd에서도 같은 시나리오 통과.
- 카메라 전체 맞춤/속성 적용 버튼/도움말을 정리하고 wheel 0.2.0 독립 자원/FK 검증.
- Task 2.3: 장면 Tree/속성 패널, primitive/mesh, 마우스 선택·이동·회전, 복제/삭제/표시.
- GUI Undo/Redo, 로봇 Base/Tool/관절 및 카메라를 포함한 프로젝트 복원, 저장 확인.
- 모델 fingerprint/변경 거부 및 부모/Tool 좌표계 연동. 전체 99 + native drag 1 test 통과.
- Task 2.2: 내용 hash의 SI mesh 자산, .rsai portable 프로젝트, atomic 저장 및 엄격한 로드 검증.
- STL/OBJ의 mm/m 단위와 원점을 보존하고 원본/제조사 CAD를 임의로 수정하거나 복사하지 않음.
- 원본 제거 후 복구/잘못된 archive·checksum·camera 검증 포함.
- Task 2.1: 장면/객체/형상/자산/로봇 상태 계약과 원자적 Scene Manager.
- 부모 좌표계, 복제/하위 삭제, bounded Undo/Redo, 단조 revision/token 무효화.
- Scene 및 기존 핵심 계산 회귀 검증 포함. Phase 3은 별도 승인 후 진행.

## 0.1.1 — S922 공식 CAD (2026-11-26)
- 공식 STEP V3.0 2024-04-29의 7개 부품/13재질/199,329 삼각형을 로컬 모델로 적용.
- 이웃 원통 면으로 6개 회전 직선 추출, 도면 425/395mm 및 메시 재조립 대조.
- Generic↔S922 전환과 CAD 상대각/영점 미보정 표시. 동역학/충돌 사양을 임의 생성하지 않음.
- hash 고정 다운로드/STEP 변환 도구. CAD 커널은 변환 시만 사용하며 기존 VTK 유지.
- 원본/파생 메시를 Git에서 제외하고 로컬 Windows 번들에만 포함.
- Generic 회귀 포함 60 tests/Ruff/pip check 통과. 실제 제어기 모델 검증은 별도 과제.
- 0.1.1 Windows 번들을 Python 경로 없는 외부 cwd에서 S922/13 actors/관절/FK/VTK 검사 통과.

## 0.1.0 — Phase 1 (2026-11-25)
- 사용자 지정 Python/test 작업 폴더와 기존 Python 3.12.14 공용 가상환경으로 전환.
- Task 1.1: 자체 Generic URDF, 엄격한 트리/제한/geometry 검증, FK/모델 인터페이스.
- 35 tests 통과, 독립 expm/해석 기준과 FK 비교. 기존 프로젝트 코드는 재사용하지 않음.
- Task 1.2: PySide6/VTK GUI, 관절 수동 조작, TCP/좌표축, 비동기 URDF/mesh 로드.
- GUI 테스트 7개/누적 42개, 실제 렌더 확인. 카메라 맞춤 회귀 수정.
- Task 1.3: Windows onedir 및 wheel 빌드/외부 cwd 검사, 리소스/metadata 포함.
- UTF-8 XML 검증 강화. 최종 누적 43 tests/Ruff/pip check 통과.
- 현재 공용 환경 유지, 무관한 패키지를 lock/배포에서 제외. S922 실모델은 미지원.
- 최종 Windows 0.1.0 번들을 Python PATH 없는 외부 cwd에서 실행/3D/관절/FK 검사 통과.
- wheel 0.1.0의 별도 폴더 자원 로딩/FK 검사 통과. Phase 2는 사용자 확인 대기.

## 0.0.1 — Phase 0 (2026-11-25)
- 별도 Python 패키지, 개발 규칙, 좌표계/아키텍처/로드맵.
- 유효성 검사 데이터 계약 및 강체 변환.
- S922 미확인 사양과 Generic 모델 구분.
- 기반 테스트 7개, Ruff 및 pip check 통과. Windows core CI와 수동 GUI CI 구성.
- 실제 설치 버전 lock과 PyBullet cp312 Windows wheel 부재 기록.
