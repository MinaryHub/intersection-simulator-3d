# 3D 교차로 교통 시뮬레이터 (Godot 4.3 + Vercel Web Export)

Godot 4.3으로 개발된 3D 교차로 교통 흐름 시뮬레이터입니다. 데스크톱(Godot 4.3)과 웹/모바일 브라우저(HTML5/WebAssembly, Vercel 정적 배포) 모두에서 실행됩니다.

- **라이브 데모 (Vercel):** https://intersection-simulator-3d.vercel.app
- **저장소:** https://github.com/knoxxr/intersection-simulator-3d

## 스크린샷

| 신호 교차로 AI 감응 & 실시간 통계 / A·B 비교 | 회전교차로 (로터리) |
|---|---|
| ![신호 교차로 및 상세 통계](screenshots/01_signal_analytics.png) | ![회전교차로](screenshots/02_roundabout.png) |

| 지하차도 입체교차 | 고가교 입체교차 (노을 모드) |
|---|---|
| ![지하차도 입체교차](screenshots/03_underpass.png) | ![고가교 입체교차](screenshots/04_overpass_sunset.png) |

| 3층 입체교차 (고가 + 지상 + 지하 동시 운영) | 야간 모드 & 4현시 좌회전 보호 신호 |
|---|---|
| ![3층 입체교차](screenshots/05_tri_level_interchange.png) | ![야간 좌회전 보호 신호](screenshots/06_night_protected_left.png) |

## 주요 기능

- **5가지 교차로 구조 실시간 전환**:
  - **신호 교차로**: 1~10차선 비대칭 차선 구성, 단면형 3D 신호등 및 좌회전 화살표(`←`) 렌즈
  - **회전교차로 (로터리)**: 곡선 차선, 양보선/상어이빨(`▽`), 교통섬, 회전 차량 우선 양보
  - **지하차도 입체교차**: 경사 램프(`-5.4m`), 터널 포털·천장 LED, 지상 측도 분리 주행
  - **고가교 입체교차**: `+6.0m` 고가 교량, T형 교각, 고가 가로등 및 하부 교차로 동시 주행
  - **3층 입체교차**: 남북 고가교(`+6.0m`) + 지상 교차로 + 동서 지하차도(`-5.4m`) 동시 운영
- **신호 제어**:
  - `스마트 감응 (AI)`, `2현시`, `4현시 (좌회전 보호 신호)`, `황색 점멸`, `전체 적색`, 적색 신호 시 우회전 허용 여부
  - **Webster 최적화**: 현재 교통량에서 예상 지체가 가장 적은 녹색 시간을 자동 계산
  - **구급차 긴급 출동**: 진행 방향을 (황색 → 전적색을 거쳐) 우선 녹색으로 전환
- **실험 & 비교**:
  - **제어 방식 비교**: 현재 설정과 최적화된 2현시·4현시·AI 감응·로터리를 **같은 교통류**로 화면 밖에서 고속 실행 (예열 90초 후 8분 × 3회 반복, 평균 ± 표준편차)
  - 현재 상태 저장(최대 8개), 증감률 자동 계산, **CSV 리포트** 다운로드 (설정·비교표·1초 단위 시계열)
  - 난수 시드 고정: 같은 설정 + 같은 시드 = 같은 결과
- **실시간 통계**:
  - 제어지체 기반 HCM **`LOS A~F`** (신호/비신호 기준 구분), 도착·통과 교통량, P95 지체, 평균 속도, 무정차 통과율
  - 방향별 대기열, 회전별 지체, 층별 통과 분담률, 도로 밖 대기 차량, 추정 공회전 CO2
- **시간대 조명 & 반응형 다국어 UI**:
  - `낮` / `노을` / `야간` 조명, 연석의 실시간 혼잡도 색상, 0.5~8배속
  - 영어/한국어 실시간 전환, 데스크톱·모바일 반응형 UI 및 멀티터치 카메라

## 시뮬레이션 모델

| 항목 | 내용 |
|---|---|
| 시간 간격 | 0.1초 고정. 결과가 화면 프레임 속도나 배속에 좌우되지 않음 (화면은 보간 표시) |
| 교통 수요 | 진입로별 대/시(veh/h) 단위 포아송 도착. 도로가 가득 차면 도로 밖에서 대기하며 지체에 포함 |
| 차량 추종 | IDM (Intelligent Driver Model), 운전자별 희망 속도·반응 시간·차간 시간 차이 |
| 교차로 통행권 | 경로별 상충 구간을 미리 계산하고 도착 예상 시간으로 진입 판단 (비보호 좌회전, 적색 우회전, 로터리 양보, 점멸 시 선착순) |
| 지체 | 실제 통행 시간 − 자유 주행 시간. 아직 빠져나가지 못한 차량의 지체도 평균에 포함 |

**한계**: 진입 후 차로 변경, 보행자, 인접 교차로와의 연동은 모델링하지 않습니다. 매개변수는 일반적인 문헌 값이며 특정 현장의 실측 자료로 보정한 것이 아닙니다.

### 코드 구조

| 파일 | 역할 |
|---|---|
| `VehicleSpawner.gd` | 교통 코어: 수요 생성, 차량 추종, 통행권 (화면과 무관하게 단독 실행 가능) |
| `SimRoute.gd`, `RouteNetwork.gd` | 주행 경로와 상충 구간 |
| `TrafficController.gd` | 신호 현시, AI 감응 제어, 긴급차량 우선신호 |
| `SimStats.gd`, `ExperimentRunner.gd` | 지표 계산, 화면 밖 반복 실험 |
| `VehicleRenderer.gd`, `RoadBuilder.gd`, `MeshBatch.gd` | 차량(인스턴싱)과 도로 렌더링 |
| `Intersection.gd`, `UIController.gd`, `Lang.gd` | 전체 조립, UI, 번역 |

## 실행 및 배포

### 1. Godot 4.3 데스크톱 실행
```bash
godot4 --path .
```

### 검증 (화면 없이 실행)
```bash
godot4 --headless --path . -s tests/sim_check.gd                       # 전체 (약 1분)
godot4 --headless --path . -s tests/sim_check.gd -- presets mega10     # 프리셋 하나
godot4 --headless --path . -s tests/sim_check.gd -- properties         # 재현성, 포화교통류율, 신호 최적화 등
godot4 --headless --path . -s tests/sim_check.gd -- fuzz count=40 seed=1  # 무작위 교차로
```
차량 겹침, 신호 위반, 교착, 차량 누락이 있으면 실패(종료 코드 1)합니다.

### 2. Web 빌드 생성 (HTML5/WASM)
파일 이름의 버전 번호는 브라우저 캐시를 피하기 위한 것입니다. 새로 빌드할 때마다 올리고 이전 `sim_v*` 파일은 지웁니다.
```bash
rm web_build/sim_v*
godot4 --headless --path . --export-release "Web" web_build/sim_v24.html
mv web_build/sim_v24.html web_build/index.html
```

### 3. Vercel 배포
- [Vercel에서 바로 Import하여 배포하기](https://vercel.com/new/import?s=https://github.com/knoxxr/intersection-simulator-3d)
