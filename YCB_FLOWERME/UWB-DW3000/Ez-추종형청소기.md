# Ez-추종형청소기

> ESP32-P4 제어기, DW3000 UWB 위치 추종 장치, LD06 LiDAR 및 주행 장치를 통합한 추종형 청소기 프로젝트

- 문서 기준일: 2026-08-07
- 워크스페이스: `UWB-DW3000.code-workspace`
- 상태: 기능 통합 및 장치별 실기 검증 진행 중

## 1. 프로젝트 개요

Ez-추종형청소기는 이동 대상이 소지한 UWB Tag를 청소기 좌우에 설치한 두 개의 UWB Anchor로 측정하고, ESP32-P4 Controller가 거리와 방향을 계산하여 대상을 따라 이동하도록 구성한 청소 로봇이다.

ESP32-P4 Controller는 화면 표시와 사용자 조작, UWB 측정값 수신, 추종 제어, LiDAR 장애물 감지, CAN 기반 구동부 제어를 담당한다. DW3000의 시간 민감한 UWB 처리는 Makerfabs ESP32 UWB 보드에서 전담하며, Master Anchor가 두 Anchor의 측정 결과를 취합하여 Controller에 UART로 전달한다.

설계의 핵심은 다음과 같다.

- UWB 무선 처리는 Makerfabs ESP32 + DW3000 보드에서 전담한다.
- ESP32-P4는 UWB 결과를 UART로 받아 위치 계산과 주행 판단에 사용한다.
- LD06 LiDAR는 주변 장애물 감지 및 안전 정지에 사용한다.
- 실제 모터 명령과 비상정지는 CAN/TWAI를 통해 전달한다.
- HMI에서 장치 상태, 거리, 방향, LiDAR 스캔 및 운전 상태를 표시한다.

## 2. 전체 시스템 구성

```text
이동 대상
└─ Tag Target (TAG0, COM12)
     │
     │ DW3000 UWB ranging / TDMA
     ▼
청소기 본체
├─ Anchor Robot Master (A0, 왼쪽, COM13)
│    ├─ Tag와 거리 측정
│    ├─ UWB Beacon 및 네트워크 동기화
│    ├─ A0/A1 결과 취합
│    └─ UART: D,{left_cm},{right_cm},{mask}\n
│         │
│         ▼
├─ ESP32-P4 Controller (COM5)
│    ├─ 거리·방향 계산 및 추종 제어
│    ├─ HMI/LVGL 화면
│    ├─ LD06 LiDAR 수신 및 장애물 판단
│    └─ CAN/TWAI 구동 명령과 비상정지
│
└─ Anchor Robot Slave (A1, 오른쪽, COM 포트 미지정)
     └─ Tag와 보조 거리 측정
```

Master Anchor A0만 Controller의 UART에 연결한다. A0와 A1의 TX를 Controller UART에 동시에 병렬 연결하지 않는다.

## 3. 워크스페이스와 프로젝트 역할

| 프로젝트 | 대상 장치 | 역할 | 빌드 환경 |
|---|---|---|---|
| `esp32p4_controller` | ESP32-P4 Controller | HMI, UWB UART 수신, 추종 판단, LiDAR, CAN/TWAI, 네트워크 기능 | ESP-IDF |
| `anchor_robot` | Makerfabs DW3000 A0/A1 | GPIO25 OPEN=A0 Master/LEFT, GND=A1 Slave/RIGHT인 공용 펌웨어 | PlatformIO / Arduino |
| `tag_target` | Makerfabs DW3000 TAG0 | 이동 대상 Tag, Beacon 동기화, Anchor별 ranging 및 결과 보고 | PlatformIO / Arduino |
| `shared` | 공통 자료 | 프로젝트 간 공통 규격과 문서 관리 | 해당 없음 |

각 펌웨어는 독립적으로 빌드하고 플래시할 수 있으며, 동일 워크스페이스에서 통신 규격과 상수 정의를 서로 비교할 수 있다. 공통 프로토콜이 안정되면 `shared`에 단일 규격으로 관리한다.

## 4. 장치별 책임 분담

### ESP32-P4 Controller

- UWB Master로부터 `D,left,right,mask` 프레임 수신
- 좌우 거리로 대상 거리와 방향 계산
- 추종 상태 머신 및 주행 명령 생성
- CAN/TWAI를 이용한 구동부 명령 및 E-STOP
- LD06 LiDAR 스캔 수신, 최근접 장애물 계산 및 안전 조건 판단
- LVGL 기반 상태, 거리, 방향, LiDAR 및 설정 화면 표시
- UWB 또는 LiDAR 데이터가 유효하지 않을 때 안전 상태 유지

Controller가 직접 DW3000 SPI, IRQ, RESET을 제어하지 않는다.

### Anchor Robot Master A0

- 장착 위치: 청소기 왼쪽 Anchor
- Anchor ID: `0xA0`
- UWB 네트워크 Master 및 Beacon 전송
- TAG0와 A0 사이 거리 측정
- Tag가 보고한 A0/A1 측정 결과 수신
- 최신 측정값과 유효 마스크를 Controller로 UART 전송
- 모터와 화면을 직접 제어하지 않음

### Anchor Robot Slave A1

- 장착 위치: 청소기 오른쪽 Anchor
- Anchor ID: `0xA1`
- TAG0의 ranging 요청에 정해진 슬롯으로 응답
- UWB 측정에만 참여하며 Controller UART에는 직접 연결하지 않음
- Master 기능, 주행 판단 및 화면 제어를 담당하지 않음

### Tag Target TAG0

- 이동 대상에 부착
- Tag ID: `0`
- A0 Beacon에 동기화
- A0/A1과 ranging 수행
- Anchor별 거리 및 응답 마스크를 UWB Report로 A0에 전달
- 주행 판단과 모터 제어를 담당하지 않음

## 5. 연결 및 통신 규격

### PC 연결 포트

| COM 포트 | 장치 | 용도 |
|---|---|---|
| `COM5` | ESP32-P4 Controller | 펌웨어 업데이트 및 시리얼 모니터 |
| `COM13` | Anchor Robot Master A0 | 펌웨어 업데이트 및 시리얼 모니터 |
| `COM12` | Tag Target TAG0 | 펌웨어 업데이트 및 시리얼 모니터 |
| 미지정 | Anchor Robot Slave A1 | 연결 후 포트 지정 필요 |

플래시 작업 전 해당 포트를 점유한 시리얼 모니터를 종료한다.

### Master A0 ↔ ESP32-P4 UART

| 신호 | Master A0 | ESP32-P4 | 설정 |
|---|---|---|---|
| A0 → P4 데이터 | GPIO17 / UART2 TX | GPIO45 / UART1 RX | 115200, 8-N-1 |
| P4 → A0 명령 | GPIO16 / UART2 RX | GPIO46 / UART1 TX | 현재 선택 기능 |
| 기준 전위 | GND | GND | 공통 접지 필수 |

- 논리 레벨: 3.3 V TTL UART
- 장거리 또는 모터 노이즈가 큰 환경에서는 RS-485 등 차동 통신 적용을 검토한다.
- RS-232 전압 신호를 TTL UART에 직접 연결하지 않는다.

### 현재 UART 데이터 프레임

```text
D,{left_cm},{right_cm},{valid_mask}\n

예: D,123,127,3
```

| 필드 | 의미 |
|---|---|
| `left_cm` | A0에서 측정한 거리(cm) |
| `right_cm` | A1에서 측정한 거리(cm) |
| `valid_mask` bit 0 | A0 거리 유효 |
| `valid_mask` bit 1 | A1 거리 유효 |

ASCII 프레임은 통합 시험 단계에서 사용한다. 제품화 단계에서는 version, type, length, sequence, timestamp, 거리(mm), quality/RSSI, flags 및 CRC-16을 포함한 바이너리 프레임으로 확장할 예정이다.

## 6. UWB 동작 흐름

1. A0가 UWB Beacon을 송신하여 프레임과 슬롯 정보를 알린다.
2. TAG0가 Beacon에 동기화하고 자신의 TDMA 슬롯을 계산한다.
3. TAG0가 A0와 A1을 대상으로 ranging을 수행한다.
4. TAG0가 거리와 응답 마스크를 UWB Report로 A0에 전송한다.
5. A0가 Report를 검증하고 좌우 거리를 UART 프레임으로 Controller에 전달한다.
6. Controller가 거리 차이로 방향을, 평균 거리로 대상과의 간격을 판단한다.
7. Controller가 LiDAR 안전 조건을 함께 확인한 후 CAN 주행 명령을 결정한다.

## 7. 현재 구현 및 진행 현황

| 구분 | 현재 상태 | 다음 확인 사항 |
|---|---|---|
| 워크스페이스 통합 | 구성 완료 | 각 프로젝트의 빌드/업로드 명령 통일 |
| Controller HMI | 기본 화면 및 추종 UI 구현 | 실기 화면 배치와 메모리 안정성 확인 |
| UWB UART 수신 | ASCII 프레임 파서 구현 | COM13↔COM5 실제 연속 수신 시험 |
| Master A0 | Beacon, ranging, Report 취합, UART 출력 구현 | COM13 빌드·플래시 후 실거리 검증 |
| Slave A1 | A1 응답 펌웨어 구현 | COM 포트 지정 및 A0/A1 동시 시험 |
| Target TAG0 | Beacon 동기화, 2-Anchor ranging, Report 구현 | COM12 빌드·플래시 후 동기화 확인 |
| LD06 LiDAR | Controller 드라이버와 스캔 UI 통합 작업 중 | COM5 빌드·플래시, 데이터와 장애물 거리 확인 |
| CAN/TWAI | Controller 초기화 및 제어 경로 존재 | 실제 구동부 연결 시험 |
| 통합 추종 | 제어 로직 존재 | 정지 상태 → 저속 → 실제 추종 순서로 검증 |
| 제품용 프로토콜 | 설계 단계 | 품질 정보, timestamp, sequence, CRC 추가 |

현재 Controller의 LiDAR/CAN/UI 관련 변경은 작업 트리에 남아 있으므로, 빌드 및 실기 검증을 완료한 뒤 체크포인트 커밋을 생성한다.

## 8. 빌드·업로드·모니터 절차

### ESP32-P4 Controller

```powershell
cd esp32p4_controller
idf.py build
idf.py -p COM5 flash monitor
```

### Anchor Robot Master A0

```powershell
cd anchor_robot
pio run
pio run -t upload --upload-port COM13
pio device monitor --port COM13 --baud 115200
```

### Tag Target TAG0

```powershell
cd tag_target
pio run
pio run -t upload --upload-port COM12
pio device monitor --port COM12 --baud 115200
```

### Anchor Robot A1

```powershell
cd anchor_robot
pio run
pio run -t upload --upload-port <확인된_COM_포트>
pio device monitor --port <확인된_COM_포트> --baud 115200
```

`anchor_robot`의 PlatformIO 설정에는 COM13이 지정되어 있다. A0는 GPIO25 OPEN, A1은 GPIO25-GND로 배선하며 다른 COM 포트는 명령행에서 지정한다.

## 9. 단계별 시험 계획

1. **독립 빌드**: 네 프로젝트를 각각 빌드하여 컴파일 오류와 라이브러리 의존성을 제거한다.
2. **장치 부팅 시험**: COM5, COM13, COM12 및 Slave 포트에서 장치 식별 로그를 확인한다.
3. **1:1 UWB 시험**: TAG0와 A0만 켜고 1 m, 2 m, 3 m 거리에서 측정값과 반복성을 기록한다.
4. **2-Anchor 시험**: A1을 추가하고 A0 로그에서 좌우 거리와 mask 변화가 정상인지 확인한다.
5. **UART 연동 시험**: A0의 `D,...` 출력이 P4에서 누락 없이 파싱되는지 확인한다.
6. **UI 시험**: 대상을 정면, 좌측, 우측으로 이동하여 화면의 거리와 방향이 실제 움직임과 일치하는지 확인한다.
7. **LiDAR 시험**: 정지 상태에서 장애물 거리, 각도, 데이터 timeout 및 UI 스캔을 확인한다.
8. **CAN 시험**: 바퀴를 지면에서 분리하거나 동력 전달을 차단한 상태에서 명령 방향과 E-STOP을 검증한다.
9. **저속 통합 시험**: 제한된 공간에서 저속으로 추종, UWB 손실, LiDAR 장애물, 재연결을 시험한다.
10. **보정 및 제품화**: Anchor baseline, 거리 offset, 품질 임계값과 timeout을 확정하고 바이너리 프로토콜로 전환한다.

## 10. 안전 원칙

- UWB 데이터가 오래되거나 유효하지 않으면 마지막 값으로 계속 주행하지 않고 감속 또는 정지한다.
- LiDAR 장애물 감지는 추종 명령보다 우선한다.
- 통신 끊김, 태스크 생성 실패, CAN 오류 시 안전 정지 상태로 전환한다.
- 실모터 최초 시험은 바퀴를 띄우거나 동력 전달을 차단하고 진행한다.
- 저속 제한과 물리적 E-STOP을 준비한 뒤 바닥 주행 시험을 시작한다.
- A0/A1 baseline과 장착 방향을 고정한 후 위치 계산을 보정한다.

## 11. 주요 결정 및 향후 과제

### 확정된 결정

- Makerfabs 보드의 ESP32가 DW3000을 직접 제어한다.
- ESP32-P4와 UWB 펌웨어는 별도 프로젝트로 유지한다.
- A0가 UWB Master이자 Controller UART 게이트웨이를 담당한다.
- A1은 보조 Anchor이며 Controller에 직접 연결하지 않는다.
- 통합 시험 중에는 사람이 읽을 수 있는 ASCII UART 프레임을 사용한다.

### 향후 과제

- Slave A1의 실제 COM 포트 지정
- 네 프로젝트 전체 빌드 성공 여부 기록
- A0/A1/Tag의 RF 채널, PAN ID, timing 상수 교차 검증
- UWB 거리 품질과 freshness 정보를 Controller까지 전달
- LiDAR 장애물 정지 거리와 재출발 조건 확정
- CAN 구동부 명령 및 피드백 규격 문서화
- 공통 통신 정의를 `shared`로 이동하여 중복 상수 제거
- 실거리 보정 결과와 통합 시험 로그 문서화

## 12. 문서 관리 원칙

- 통신 형식이나 핀 배치 변경 시 이 문서와 소스의 주석을 함께 갱신한다.
- 확인하지 않은 기능은 `완료`가 아니라 `구현`, `시험 필요`, `설계`로 구분한다.
- 장치별 펌웨어 변경 후 독립 빌드와 연결 시험 결과를 기록한다.
- 안전 임계값은 추정값으로 확정하지 않고 실제 장착 상태에서 측정 후 결정한다.
