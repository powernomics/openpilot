# 스팅어 dev4 변경 설명서

기준은 openpilot v1.0 `release-tizi`의 [4cbaf87](https://github.com/commaai/openpilot/commit/4cbaf87aa42dba546c8b9cc019bf1a6a6733d2e7)입니다.

**현재 5단계까지 적용했습니다.** [배선 설정](#3-스팅어-scc-배선-설정)에서 개조를 선택하면 다음 주행부터 순정 SCC 신호는 CAN2에서만 읽습니다. 롱컨이 차량으로 보내는 SCC11에 순정 차간거리 1~4단을 반영합니다. 실제 추종 간격과 가감속 계산은 스톡 그대로입니다.

## 1. 순정 SCC 차간거리 단계 수신

2018~2020년형 스팅어(`KIA_STINGER`)에서 순정 SCC가 가감속을 담당할 때, 핸들로 선택한 차간거리 단계를 차량 상태에 기록합니다.

| 순정 SCC11의 TauGapSet | 차량 상태의 leadDistanceBars |
|---|---|
| 1·2·3·4 | 선택한 단계 그대로 |
| 최초 수신 전 또는 0·5·6·7 | 0 (유효한 단계 없음) |
| 수신 중단 | 스톡 파서가 저장한 마지막 값이 남을 수 있음 |

미개조는 기본 CAN0을 사용하고 개조는 CAN2를 사용합니다. 별도 타이머, 카운터 검사, 기본 4단 대입은 추가하지 않았습니다. 단계 값만으로 신호가 현재도 들어오는지 알 수 없습니다.

1단계에서는 순정 SCC 모드만 다뤘습니다. 롱컨 알파의 CAN2 수신은 2단계에 설명합니다.

### 검토할 코드

- [car.capnp](../opendbc_repo/opendbc/car/car.capnp)에서 수신용 `CarState.CruiseState.leadDistanceBars`를 추가했습니다. 스톡의 동명 HUD 송신 필드는 그대로입니다.
- [carstate.py](../opendbc_repo/opendbc/car/hyundai/carstate.py)의 `CarState.update`에서 기존 순정 SCC 분기의 `cp_cruise`를 읽습니다.
- [test_stinger_scc_gap.py](../opendbc_repo/opendbc/car/hyundai/tests/test_stinger_scc_gap.py)에서 초기값, 단계 전환, 범위 밖 값, 버스 구분과 롱컨의 자체 송신값 수신 여부를 확인합니다.

### 검증 범위

합성 CAN 단위 테스트 2개가 통과했습니다. 별도 스톡 대조 시험에서 3개 차종, 롱컨 켜짐·꺼짐, 수신 버스 설정 2종을 조합한 204개 입력의 기존 차량 상태값과 파서의 메시지 목록이 일치했습니다. CAN2는 설정을 모의한 시험입니다. 실차 확인은 하지 않았습니다.

## 2. 롱컨 알파에서 CAN2의 순정 SCC11 수신

2018~2020년형 스팅어에서 롱컨 알파가 켜지면 차간거리 단계는 CAN2의 SCC11만 읽습니다. CAN0에 openpilot이 보낸 SCC11은 읽지 않습니다. 순정 SCC 모드의 배선별 경로는 3절에 정리했습니다.

| CAN2 입력 | 차량 상태에 기록하는 단계 |
|---|---|
| 한 번도 수신하지 않음 | 0 |
| 정상 길이의 SCC11 수신 | 1~4는 그대로, 그 외는 0 |
| 수신 중단 또는 8바이트가 아닌 메시지 | 마지막으로 기록한 값 유지. CAN0으로 전환하지 않음 |
| 정상 길이의 SCC11 재수신 | 수신한 단계로 갱신 |

### 추가한 처리와 이유

- [carstate.py](../opendbc_repo/opendbc/car/hyundai/carstate.py)에서 CAN2 전용 수신기를 만듭니다. 기존 CAN2 파서에 메시지를 함께 등록하면 차선 보조 신호가 느리거나 없을 때 통신 끊김 판정 시점이 달라졌습니다. 전용 수신기는 기존 `canValid`와 `canTimeout` 계산에 넣지 않습니다.
- [interface.py](../opendbc_repo/opendbc/car/hyundai/interface.py)에서 CAN2의 SCC11·12에 대해 8바이트 길이를 확인합니다. 잘린 3바이트 메시지에도 단계 비트가 남아 잘못 갱신되는 현상을 재현했습니다. 미개조의 기존 차량 파서에는 원본을 그대로 전달합니다. 개조는 같은 길이 검사를 거친 입력을 사용합니다.
- 수신기의 50Hz는 메시지 주기 설정입니다. 차간거리 단계에 별도 대기시간, 만료시간, 카운터 또는 체크섬 검사를 추가하지 않았습니다. 신호가 끊겨도 마지막 단계가 남으므로 현재 수신 여부를 단계 값만으로 판단할 수 없습니다.

### 적용 범위와 검증

CAN2의 앞차 거리와 상대속도는 수신기 안에서만 해석합니다. 앞차 추종, 시간 간격, 계기판 송신, 가속·정차·출발·제동에는 연결하지 않았습니다. 개조 선택에 따른 레이더와 Panda의 동작은 4절에 정리했습니다.

[합성 CAN 테스트](../opendbc_repo/opendbc/car/hyundai/tests/test_stinger_scc_gap.py)는 CAN0과 CAN2에 서로 다른 단계를 넣고 메시지 순서, 누락, 잘린 입력, 재수신을 확인합니다. 별도 1단계 대조 시험에서 합성 입력 2,200건의 기존 차량 상태와 통신 판정, 동일 제어 입력에 대한 송신 메시지 5,069개가 일치했습니다. 시험 중 실제 차량에 메시지를 보내지 않았습니다.

## 3. 스팅어 SCC 배선 설정

**설정 → 토글 → 스팅어 SCC 배선**에서 미개조 또는 개조를 선택합니다. 주행 중에도 저장할 수 있습니다. 현재 주행의 수신 경로는 유지되며 다음 주행 시작 시 적용됩니다. 스톡 차량 식별 결과가 2018~2020년형 스팅어일 때만 적용합니다. 배선을 자동 판별하지 않습니다.

| 설정 | 순정 SCC 작동 중 | openpilot 롱컨 작동 중 |
|---|---|---|
| 미개조 (기본값) | 순정 SCC11·12를 CAN0에서 수신 | 차간거리 단계는 CAN2에서 수신. 레이더 제어는 스톡 유지 |
| 개조 | 순정 SCC11·12를 CAN2에서만 수신 | 차간거리 단계와 순정 SCC 경고 신호를 CAN2에서만 수신 |

- [toggles.py](../openpilot/selfdrive/ui/layouts/settings/toggles.py)에서 주행 중 버튼을 잠그던 조건을 제거했습니다. 저장 실패 시 저장값을 다시 표시하고 [오류 안내](../openpilot/selfdrive/ui/translations/app_ko.po)를 띄웁니다.
- [stinger_scc.py](../openpilot/selfdrive/car/stinger_scc.py)는 Params 경로의 상위 폴더에 `stinger-dev4-scc-wiring`을 저장합니다. `modified`는 개조, `factory`는 미개조입니다. 파일이 없거나 읽을 수 없거나 다른 값이면 미개조로 처리합니다. dev2 설정 파일은 읽거나 쓰지 않습니다.
- [card.py](../openpilot/selfdrive/car/card.py)는 차량 식별 직후 설정을 한 번 적용합니다. 3단계에서 차간거리 단계만 CAN2로 옮겼을 때는 순정 SCC 모드에서 CAN0의 SCC11이 없으면 통신 오류가 났습니다. 4단계에서 이 문제를 수정했습니다.

## 4. 개조 차량의 순정 SCC 수신을 CAN2로 통일

[stinger_scc.py](../openpilot/selfdrive/car/stinger_scc.py)의 `apply_stinger_wiring`에서 스톡의 차량 설정과 Panda 설정에 각각 `CAMERA_SCC`를 지정합니다. 이 이름은 SCC를 CAN2에서 받는 스톡 방식입니다. 차량 식별 결과와 롱컨 활성화 여부는 바꾸지 않습니다.

- **순정 SCC**에서 작동 가능 여부, 작동 상태, 정차 표시, 설정 속도, 차간거리 단계, 경고를 [기존 CAN2 파서](../opendbc_repo/opendbc/car/hyundai/carstate.py)로 읽습니다. Panda도 SCC12를 CAN2에서 검사합니다. 취소·재개 버튼 명령은 CAN2로 보냅니다.
- **롱컨**에서 차간거리 단계는 기존 CAN2 전용 수신기가 읽고, SCC12 경고와 차량 식별 시 감지된 FCA11은 스톡 CAN2 파서가 읽습니다. SCC12가 끊기면 스톡 통신 검사가 반응합니다. 전용 수신기의 SCC11만 끊어지면 마지막 단계가 남을 수 있습니다. CAN0으로 대체하지 않습니다.
- **송신과 레이더**에서 [스톡 초기화](../opendbc_repo/opendbc/car/hyundai/interface.py)는 개조 롱컨일 때 레이더 비활성화 요청을 보내지 않습니다. [carcontroller.py](../opendbc_repo/opendbc/car/hyundai/carcontroller.py)도 이때 CAN0의 비활성화 유지 메시지(`0x7D0`)를 보내지 않도록 맞췄습니다. [스톡 CAN2 방식](../opendbc_repo/opendbc/car/hyundai/hyundaican.py)에 따라 FCA11·12를 새로 만들어 보내지 않습니다. openpilot이 차량에 보내는 SCC11~14 제어 명령은 CAN0을 유지합니다.
- **유지한 동작**에는 차량 속도와 핸들 버튼 등 CAN0의 일반 신호, CAN1 레이더 경로, 스톡의 통신 오류 검사와 [Panda 검사 코드](../opendbc_repo/opendbc/safety/modes/hyundai.h)가 포함됩니다. 가속 상한, 출발 대기 조건, 반대 버스로 넘어가는 조건을 추가하지 않았습니다.

### 검증 결과

- [배선 및 통신 테스트](../openpilot/selfdrive/car/tests/test_stinger_scc.py) 7개와 [차간거리 테스트](../opendbc_repo/opendbc/car/hyundai/tests/test_stinger_scc_gap.py) 4개가 통과했습니다. 개조 순정 SCC 모드에서 CAN0의 SCC11·12 없이 정상 수신했습니다. CAN2를 끊고 CAN0만 보내자 통신 오류가 났고 CAN2 복구 후 정상으로 돌아왔습니다.
- 롱컨과 FCA 유무를 조합해 CAN2만 보낸 경우와 CAN0에 반대 값도 함께 보낸 경우를 비교했습니다. 합성 입력 1,600건의 차량 상태, 액추에이터 출력과 송신 메시지 2,856개가 일치했습니다.
- 앞 단계의 2,200건을 다시 대조했습니다. 기존 차량 상태와 액추에이터 출력이 같았고, 송신 차이는 CAN2 롱컨 시험의 `0x7D0` 3건이 빠진 것뿐이었습니다. 이 대조 시험은 양쪽에 같은 CAN2 설정을 준 결과입니다.
- 스톡 현대차 Panda 검사 496개 중 450개가 통과했고 46개는 건너뛰었습니다. 별도 C 시험에서 릴리스와 테스트 빌드의 배선별 수신 경로를 확인했습니다. [스톡 릴리스 빌드](../opendbc_repo/opendbc/safety/modes/hyundai_common.h)는 롱컨 요청 비트를 사용하지 않습니다. 롱컨을 지원하는 테스트 빌드에서는 롱컨 작동 중 핸들 버튼으로 제어 허용 여부를 판단합니다. 이 동작은 수정하지 않았습니다.
- 화면은 기기와 그리기 기능을 모의하고 실제 버튼과 한국어 번역을 사용했습니다. 주행 전·주행 중·보조 작동 중 양방향 선택과 저장, 화면 재생성, 저장 실패 시 복원을 확인했습니다.

실제 comma 3X 펌웨어와 화면, 개조 배선, 실차의 순정 경고·제동 동작은 검증하지 않았습니다. 주행 기록을 읽거나 실제 차량에 메시지를 보내지 않았습니다.

## 5. 롱컨에서 순정 차간거리 1~4단 송신

기존에는 순정 SCC가 4단을 보내도 openpilot 주행 성향이 ‘표준’이면 송신값이 2단이었습니다. [controlsd.py](../openpilot/selfdrive/controls/controlsd.py)의 `Controls.publish`에서 HUD 차간거리 값을 정하는 한 줄을 변경했습니다.

| 차량 상태에 기록된 단계 | 롱컨에서 CAN0으로 보내는 SCC11의 TauGapSet |
|---|---|
| 1·2·3·4 | 해당 단계 그대로 |
| 0 (최초 미수신 또는 범위 밖 값) | 기존 주행 성향에 따른 1·2·3단 |
| 수신 중단으로 파서에 직전 단계가 남은 경우 | 남아 있는 단계 |

스팅어 수신부에서 이미 1~4단을 확인하므로 송신부에 같은 검사를 추가하지 않았습니다. [hyundaican.py](../opendbc_repo/opendbc/car/hyundai/hyundaican.py)는 HUD의 단계 값을 그대로 패킷에 넣습니다. 순정 SCC 모드에서는 openpilot이 SCC11을 별도로 송신하지 않습니다. 주행 성향 설정, 실제 추종 시간, 가속·정차·출발·제동 계산은 바꾸지 않았습니다.

### 검증 결과

스톡과 수정본의 `Controls.publish`를 각각 실행했습니다. 프로세스 간 통신은 메모리로 대체하고 실제 메시지 형식과 현대차 CAN 인코더·디코더를 사용했습니다. 2018~2020년형 스팅어, 2022년형 스팅어, 쏘나타에 주행 성향 3종, 배선 설정 2종, 롱컨 켜짐·꺼짐을 조합했습니다.

합성 입력 1,440건에서 송신 메시지 2,619개를 비교했습니다. 달라진 72개는 모두 SCC11의 차간거리 단계 비트뿐이었습니다. 순정 4단이 송신되는 36건 모두 4단으로 해석됐습니다. 같은 제어 입력에서 액추에이터 출력은 일치했습니다. 실차 계기판 표시와 실제 주행 간격은 확인하지 않았습니다.
