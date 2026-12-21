# PX4 Gazebo X500 롤·피치 제어 실험

이 디렉터리는 PX4-Autopilot v1.16.0의 `mc_rate_control`에 피치 단독 실험과 [조종기 롤·피치 전환](#조종기로-롤피치-제어기-전환)을 추가한다. X500의 호버 부근에서 PID와 APE-DSC 후보 출력을 비교하려는 목적이다. 데스크톱에서 수행한 3축 모터 포화 실험과 기체, 제어 주기, 할당기가 다르다. 실제 기체용 검증은 하지 않았다.

## Ubuntu에서 실행

이 버전의 `GeneratedApe.hpp`는 Loopsym의 3축 APE-DSC 모델에서 생성했다. `ApePitch.hpp`가 생성된 피치 미분 함수를 호출한다. 블록 편집 후 프로젝트 루트에서 다음 명령으로 새 헤더, 독립 시험 코드와 Ubuntu용 패키지를 함께 만든다.

```powershell
.\.venv\Scripts\python.exe -m loopsym.ape_codegen research/ape/clip.json results/ape-cpp-next --sitl px4/ape_sitl
```

Ubuntu에서는 압축 파일을 새 폴더에 풀고 `ape-sitl`로 이동한다. 이미 사용한 실험 디렉터리에 다른 버전의 코드가 있으면 새 실험 경로를 선택한다.

[PX4 v1.16 개발 환경](https://docs.px4.io/v1.16/en/dev_setup/dev_env_linux_ubuntu)과 [Gazebo 시뮬레이션](https://docs.px4.io/v1.16/en/sim_gazebo_gz/)을 따른다. Ubuntu 22.04 또는 24.04, Gazebo Harmonic, PX4 빌드 도구가 필요하다. 호스트의 가상 디스크 여유도 확인한다. 다음 명령은 이 디렉터리에서 실행한다.

```bash
bash run.sh "$HOME/PX4-Autopilot" "$HOME/loopsym-px4-116" smoke
```

첫 인자는 v1.16.0 커밋을 보유한 로컬 PX4 저장소, 둘째는 새 실험 디렉터리다. `prepare.py`는 별도 로컬 복제본을 만들어 해당 커밋에서만 코드를 삽입한다. 원본 저장소의 작업 파일은 수정하지 않는다. 복제본은 Git 객체를 원본에서 빌려 쓰므로 원본을 유지한다. 로컬에 없는 서브모듈은 PX4 빌드 중 네트워크가 필요할 수 있다. 이 패키지는 시스템 패키지를 자동 설치하지 않는다.

아직 PX4 개발 환경이 없다면 새 경로에 다음과 같이 준비한다. 공식 설치 스크립트는 시스템 패키지와 설정을 변경하므로 내용을 먼저 확인한다. 설치 후 Ubuntu를 다시 시작하고 위 명령을 실행한다.

```bash
git clone --branch v1.16.0 --recursive https://github.com/PX4/PX4-Autopilot.git "$HOME/PX4-Autopilot"
bash "$HOME/PX4-Autopilot/Tools/setup/ubuntu.sh" --no-nuttx
```

## 실행 모드

| 세 번째 인자 | 동작 |
|---|---|
| `smoke` | C++ 단독 시험 후 헤드리스 X500을 띄운다. `shadow` 표시, 생성 코드의 10° 초기 표본 미분값 출력, X500 브리지, 서로 다른 시각의 자세 표본 2개를 확인한 다음 종료한다. 자동 시동과 이륙 명령을 보내지 않는다. |
| `off` | 기본 PX4 PID만 사용한다. |
| `shadow` | 비행 조건에서 APE-DSC 후보를 계산하고 PID 출력을 그대로 보낸다. |
| `pitch` | 비행 조건에서만 피치 후보를 PID 대비 ±0.08, 절대값 1 이내로 제한해 보낸다. |
| `switch` | 기본 PID로 시작한다. Stabilized·Altitude·Position에서 QGC로 할당한 스위치로 롤과 피치의 APE를 동시에 선택한다. |

`smoke`의 확인 로그는 실험 디렉터리의 `build/loopsym-smoke.log`에 남는다. 성공해도 비행 중 제어 성능은 따로 검증해야 한다. 다른 모드는 PX4 콘솔을 유지한다. 네 번째 인자로 `fly`를 주면 `flight.py`가 기본 시나리오(2.5 m 이륙, 10 s 호버, `DO_REPOSITION`으로 북 3 m·1 m/s, 15 s, 원위치, 15 s, 착륙)를 자동 비행하고 종료한다. 이때 `SDLOG_PROFILE=57`(기본, 시스템 식별, 고속, 디버그)로 250 Hz 토크·각속도와 `debug_array`(LOOPSYM, 슬롯 설명은 `ApeAdapter.hpp`)를 ULog에 남긴다. 분석은 `python -m tools.analyze_ape_sitl --out <새 경로> off=<ulg> shadow=<ulg> pitch=<ulg>`. 환경 변수 `LOOPSYM_APE_MODE`가 없으면 실험은 꺼진다. CMake는 `px4_sitl_default`에만 코드를 포함한다.

```bash
bash run.sh "$HOME/PX4-Autopilot" "$HOME/loopsym-px4-116" shadow
```

시뮬레이션 중 조건이 성립하면 0.5초마다 `LOOPSYM_APE pitch` 뒤에 기본 PID, 원 후보, 전송값, 할당 잔차를 기록한다. 먼저 `off`와 `shadow`에서 동일 시나리오의 피치 응답, 각가속도, 제어할당 잔차를 비교한다. 정규화 스케일과 부호를 식별한 뒤 `pitch` 효과를 평가한다.

## 조종기로 롤·피치 제어기 전환

`switch`는 **제어기 선택**에 쓰는 X500 SITL 실행 옵션이다. PX4의 비행모드 번호와 모드 스위치는 유지한다. Stabilized, Altitude, Position 중 하나에서 별도 2단 스위치로 두 축을 함께 바꾼다. [실제 SITL 시험 결과](../../docs/ape_sitl_tx16s.md)를 함께 참고한다. PX4가 만드는 자세 목표와 요 제어, 추력, 제어할당은 유지한다. APE를 선택하면 두 축의 자세 오차와 동체 각속도로 계산한 토크를 사용한다. 기존 PID도 계속 계산해 보정량 제한과 복귀에 이용한다.

### 조종기 사용

저장소 루트에서 실행한다. 기존 통합 복제본은 이전 연결 코드가 정확히 일치할 때만 갱신한다. 새 경로는 `run.sh`가 준비한다.

```bash
B="$HOME/px4-v116-baseline"
A="$HOME/loopsym-px4-116"
if test -f "$A/src/modules/mc_rate_control/ApePitch.hpp"; then
  python3 px4/ape_sitl/prepare.py "$B" "$A" --upgrade --landing || exit 1
  cp px4/ape_sitl/{ApePitch,ApeAdapter,GeneratedApe}.hpp "$A/src/modules/mc_rate_control/"
fi
bash px4/ape_sitl/run.sh "$B" "$A" switch
```

#### RadioMaster TX16S와 QGC에서 채널 선택

시동을 걸지 않은 상태에서 **Vehicle Setup → Flight Modes → Switch Settings → APE roll / pitch**를 연다. 이 항목은 아래 패치를 적용한 QGC에서 `RC_MAP_APE_SW`를 제공하는 SITL에 연결했을 때만 나타난다. 배포판 QGC를 그대로 쓸 경우 **Parameters**에서 `RC_MAP_APE_SW`를 검색해 설정할 수 있다. 초기값 0은 미할당이며 PID를 유지한다. 실제 송신기 스위치와 출력 채널의 연결은 TX16S 모델 설정에서 정한다.

| 연결 | TX16S 및 QGC에서 확인할 점 | APE roll / pitch |
|---|---|---|
| SITL이 `input_rc`로 받는 수신기 채널 | 사용 중인 스틱·아밍·모드·킬·AUX와 겹치지 않는 2단 스위치를 빈 채널에 연결한다. PX4의 RC 입력 선택과 보정을 확인한다. 자동 시험의 `COM_RC_IN_MODE`는 0이다. | `Channel 1`~`Channel 18` 중 사용 가능한 채널. 예를 들어 CH12는 값 12 |
| TX16S를 PC의 USB 조이스틱으로 사용 | 조이스틱 보정에서 스위치가 추가 축으로 표시돼야 한다. QGC의 **Joystick → Additional Axes → Send using MANUAL_CONTROL**을 선택하고 해당 Aux 축이 양쪽 끝까지 움직이는지 확인한다. 이 SITL의 조이스틱 설정은 `COM_RC_IN_MODE=1`이다. | `Joystick AUX 1`~`Joystick AUX 6` 중 해당 축. 값은 19~24이며 AUX4는 22 |

USB 장치가 해당 스위치를 버튼으로만 노출하면 이 축 선택 방식으로는 입력되지 않는다. TX16S의 채널 번호와 USB 조이스틱의 Aux 순번은 다를 수 있다. 실물 TX16S 연결은 미검증이다.

1. 기존 `RC_MAP_ARM_SW`, `RC_MAP_FLTMODE`, `COM_FLTMODE*`와 `RC_MAP_AUX1`을 유지한다. 이미 PX4 기능에 매핑된 수신기 채널과 충돌하거나 입력 소스가 일치하지 않으면 PID가 유지된다.
2. 수신기는 PX4 콘솔에서 `listener rc_channels -n 1`로 `channels[채널번호-1]`을, 조이스틱은 `listener manual_control_setpoint -n 1`로 선택한 `auxN`을 확인한다. 각 스위치 위치에서 별도 실행해 보정된 값이 −1과 +1을 오가는지 본다.
3. 설정을 유지할 때는 먼저 위의 일반 `switch` 세션에서 설정하고 PX4 콘솔의 `param show RC_MAP_APE_SW`로 값을 확인한 후 저장한다. `switch fly`와 `LOOPSYM_TOUCH_FILTER=2` 시험은 종료 시 파라미터 파일을 시작 전 상태로 복원한다.
4. 스위치를 낮춘 채 이륙하고 0.5 m 이상에서 지원 모드를 선택한다. 낮은 위치(< −0.5)가 먼저 확인된 뒤 높은 위치(> +0.5)를 80 ms 이상 유지하면 APE가 켜진다. 낮추면 다음 유효 제어 표본에서 PID로 돌아간다. 콘솔과 MAVLink 상태 메시지에 `Attitude: APE roll + pitch` 또는 `Attitude: PX4 PID`가 표시된다. PX4 비행모드 표시는 그대로다.
5. 수신기 또는 조이스틱 프레임이 150 ms 이상 끊기거나 RC 조종 입력이 400 ms 이상 오래됐을 때, 비지원 모드, 시동 해제, failsafe, 저고도에서는 PID로 돌아간다. 복구 후 낮음→높음 순서를 다시 거친다. 자세 목표가 축별 약 10°를 넘거나 실제 자세가 약 15°를 넘는 등 APE 입력 범위를 벗어나면 두 축 모두 PID로 복귀한다. 범위 내로 돌아오면 유효한 선택을 유지하는 동안 다시 계산한다. 호버 주변의 작은 조작용이다.

착지 보정을 추가하려면 `LOOPSYM_TOUCH_FILTER=2 bash px4/ape_sitl/run.sh "$B" "$A" switch`로 시작한다. 자동 착륙에서는 수동 APE 선택이 해제되며 접지 보정은 독립적으로 작동한다. 착지 보정은 평평한 기본 월드의 이륙 지점과 같은 높이에서만 시험했다. 모의 RC 자동 비행과 착지 보정 2는 종료할 때 통합 트리의 기존 두 파라미터 파일을 복원하므로, 유지할 조종기 설정은 해당 시험 전의 일반 SITL 세션에서 저장한다.

#### QGC 소스에 메뉴 추가

이 작업 공간의 SentiFly에는 이미 적용했다. 다른 체크아웃에서 적용하려면 제공한 [QML 패치](qgc-ape-switch.patch)를 사용한다. 기준은 SentiFly `55e05b81f`이며 다른 QGC 버전에서는 메뉴 구현이 다를 수 있다.

```bash
Q="$HOME/qgroundcontrol"
PATCH="$PWD/px4/ape_sitl/qgc-ape-switch.patch"
git -C "$Q" apply --check "$PATCH" && git -C "$Q" apply "$PATCH"
cmake --build "$Q/build/ReleasePkg" --target SentiFly --parallel 4
```

### 가상 RC 자동 비행

`switch fly`는 로컬 SITL에서만 모의 RC 입력을 보낸다. 실제 조종기와 다른 GCS 조종 입력은 연결하지 않는다. `pymavlink`, `pyulog`, `numpy`, Gazebo Harmonic Python 모듈이 필요하다.

```bash
R="$PWD/results/ape-sitl-switch-$(date +%Y%m%d-%H%M%S)"
LOOPSYM_RC_CHANNEL=12 LOOPSYM_TOUCH_FILTER=2 LOOPSYM_CONTACT_DIR="$R/rails" \
  bash px4/ape_sitl/run.sh "$B" "$A" switch fly || exit 1
python3 px4/ape_sitl/verify_switch.py --out "$R" "$R/rails"
python3 -m tools.analyze_ape_contact --out "$R/landing.csv" --plot "$R/contact.png" "$R/rails"
```

일반 자동 비행의 복귀 직후 Position→Altitude→Stabilized 순서로 비행한다. 각 모드에서 양방향 스틱 입력을 주고 선택한 채널을 1000→2000→1000으로 바꾼다. 자동 시험에만 쓰는 `LOOPSYM_RC_CHANNEL`은 5~18이면 모의 RC, 19~24이면 MAVLink 2 조이스틱 AUX1~6이다. 생략하면 자동 시험에서만 CH6을 쓴다. Position에서는 260 ms 신호 공백과 높은 상태로 복구되는 경우도 시험한다. 이후 Position에서 자세를 정리하고 자동 착륙한다. 비행별 `segments.csv`, `tracking.csv`, `switching.csv`에 시험 구간, 추종 오차, 토크 RMS, 전환 지연을 기록한다. `PASS`에는 모드 유지, 실제 출력 전환, 신호 손실 복귀 검사가 포함된다. 보정 2에서는 NAV_LAND부터 로그 끝까지 두 축의 토크가 각각 0.03 이하인지도 검사한다. 실제 접촉 시각, 토크 표본 일치 및 모터 상한은 별도 접촉 분석으로 확인한다.

## 구현 경계

- [PX4 제어 루프](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/mc_rate_control/MulticopterRateControl.cpp)가 기본 각속도 PID를 계산한 직후 설정에 따라 피치 또는 롤·피치 토크를 선택한다. 요, 추력 및 PX4 제어할당기를 유지한다.
- `ApeAdapter.hpp`는 목표·측정 자세의 피치 차, 동체 각속도, 각가속도를 사용한다. 착륙 감지, 자세제어 비활성, 배터리 스케일 활성, 오래된 신호, 허용 자세 범위 이탈 등에서는 APE 상태를 초기화하고 PID로 복귀한다. 선택한 접지 필터는 APE 비활성 구간의 PID에만 적용된다.
- `ApePitch.hpp`는 기준 자세를 각 표본 내에서 일정하다고 가정하고 최대 0.5 ms 간격의 전진 오일러로 내부 상태를 적분한다. 직전 명령에서 최신 축별 `unallocated_torque`을 뺀 값을 관측기에 사용한다. 시각이 정확히 일치하지 않을 수 있고 모터 동특성이 빠져 있는 추정값이다.
- 제어 입력은 PX4 정규화 토크다. 1 단위당 200 rad/s²는 호버 부근의 임시 가정이다. [X500 모델](https://github.com/PX4/PX4-gazebo-models/blob/e05f4312d3f28aa621157610584a4870406cb6d3/models/x500_base/model.sdf)의 동체 관성을 사용하지만 전체 관성과 실제 전달 이득은 따로 식별해야 한다.
- Windows에서 C++ 코어와 모의 메시지 연결을 시험할 수 있다. 실제 PX4 빌드와 Gazebo 실행 판정에는 Ubuntu의 `smoke` 결과가 필요하다.

## X500 보정 실험

[실제 Gazebo SITL 반복 결과](../../docs/ape_sitl_ubuntu.md#보정-후-반복-비행)에서 호버 진동과 PID 복귀 직후의 토크 변화량이 줄었다. 접지 시 피치 토크 보정은 [별도 옵션](#x500-접지-시험)으로 제공한다. `LOOPSYM_APE_TUNED`를 지정하지 않으면 기존 동작을 사용한다.

저장소 루트에서 아래처럼 실행한다. 자동 비행은 `pymavlink`, 분석은 `numpy`, `pyulog`, `matplotlib`를 쓴다. PX4 통합 트리가 이미 있으면 같은 v1.16.0 오버레이인지 확인하고 Loopsym 헤더를 복사한다. `run.sh`는 세 헤더가 다르면 중단한다. 시뮬레이터는 한 번에 하나만 실행한다.

```bash
B="$HOME/px4-v116-baseline"
A="$HOME/loopsym-px4-116"
if test -f "$A/src/modules/mc_rate_control/ApePitch.hpp"; then
  python3 px4/ape_sitl/prepare.py "$B" "$A" --upgrade || exit 1
  cp px4/ape_sitl/{ApePitch,ApeAdapter,GeneratedApe}.hpp "$A/src/modules/mc_rate_control/"
fi
LOOPSYM_APE_TUNED=1 bash px4/ape_sitl/run.sh "$B" "$A" smoke
LOOPSYM_APE_TUNED=1 bash px4/ape_sitl/run.sh "$B" "$A" pitch fly
```

| 환경변수 | 기본값 | 보정 시 기본값 | 단위와 범위 |
|---|---:|---:|---|
| `LOOPSYM_APE_TUNED` | 0 | 1 | 1이면 X500용 초기 상태와 입력 보정 사용 |
| `LOOPSYM_APE_SCALE` | 200 | 153 | 관측기 공칭 가속도 계수, 50~400 |
| `LOOPSYM_APE_DELAY` | 0 | 7 | 0은 기존 직전 명령 사용, 1~16은 k−N 표본 사용 |
| `LOOPSYM_APE_CONVERSION` | 200 | 200 | PID 초기화와 후보 토크 환산 계수, 50~400 |
| `LOOPSYM_APE_GATE` | 0 | 1 | 1이면 로컬 원점보다 0.5 m 초과 높을 때만 활성화 |
| `LOOPSYM_APE_RESET_I` | 0 | 1 | 1이면 APE가 활성화된 축의 PID 적분항을 초기화 |

계수는 정규화 피치 토크 단위당 rad/s²이다. 모든 값은 정수이고 개별 설정이 보정 기본값보다 우선한다. 잘못된 설정에서는 PID로 복귀하며 `flight.py`는 요청 모드와 기동 모드가 다르면 이륙하지 않는다. 명령 이력은 직전 전송값과 최신 할당 잔차를 한 쌍으로 저장한다. 초기화 뒤에는 이력이 찰 때까지 가장 오래된 유효 쌍을 사용한다. 고도 조건은 평평한 X500 기본 월드와 이륙 지점의 로컬 원점을 전제한다.

보정은 기준 모델의 `estimated=True` 방식으로 각 적분 단계에서 각가속도 입력에 `v + ξ`를 쓴다. 관측기의 초기 γ는 `2√4000`이다. 피치 오차에는 기준 모델의 슬라이딩 면 기울기를 PX4 `MC_PITCH_P=6.5`에 맞추는 계수를 곱한다. 측정 각속도, 실제 오차의 유효성 검사, PID 대비 ±0.08 제한과 γ 보호 한계는 유지한다. 이 수치는 저장소 기준 모델과 X500용이다. 모델의 α 또는 슬라이딩 면 계수를 바꾸면 함께 재검토한다.

`debug_array`의 11~20번 슬롯은 순서대로 γ, ξ, 복귀 사유, 관측기에 사용한 할당 명령 추정값, 명령 경과 시간(s), 관측기 이득, 지연 설정, 환산 계수, 고도 조건 설정, 보정 설정이다. 사유 0은 정상, 1은 비행 조건 해제, 2는 신호 누락·노후 또는 적분 초기화 요청, 3은 입력 범위 이탈, 4는 비유한 내부 상태, 5는 γ 초과, 6은 |ξ| 초과, 7은 고도 조건 미충족이다. 초기화 표본은 초기화 직전 γ와 ξ를 기록한다. 21번 슬롯은 피치 PID 적분 초기화 설정, 22번은 실제 초기화 요청이다. `off`와 `shadow`에서는 적분기를 변경하지 않는다.

기존 통합 트리에서는 `--upgrade`가 v1.16.0의 이전 Loopsym 연결 코드와 정확히 일치하는 경우에만 `MulticopterRateControl.cpp`의 연결 부분을 갱신한다. 다른 수정이 있으면 새 통합 트리를 사용한다. PID는 출력 계산 뒤 적분항을 갱신하므로 APE 활성 표본에서 그 갱신을 지우면 다음 PID 복귀 때 미사용 적분이 한꺼번에 적용되는 현상을 줄일 수 있다.

분석 결과의 `landing.png`는 각 비행의 착륙 구간 최대 절대 토크 시각을 0 ms로 맞춰 그린다. `metrics.csv`의 `since_active_ms`는 그 시각까지 마지막 APE 작동 표본에서 지난 시간이다. shadow에서는 후보 계산을 뜻한다. `ground_contact_after_peak_ms`와 `maybe_landed_after_peak_ms`는 피크에서 해당 감지 플래그가 켜진 시각까지의 차이로, 음수이면 감지 신호가 먼저다. 토크와 같은 시각의 디버그 표본이 없으면 피크 시점 PID와 APE 상태는 비워 둔다.

## X500 접지 시험

기본값은 기존 착륙과 같다. 아래 두 옵션은 평평한 기본 월드, 이륙 지점으로 돌아와 자동 착륙하는 X500 SITL에서만 평가했다. 기존 트리에는 먼저 착륙 속도 보정 코드를 설치한다. 새 트리는 `run.sh`가 준비한다. 접촉 기록에는 Gazebo Harmonic의 Python 모듈 `gz.transport13`과 `gz.msgs10`이 필요하다.

```bash
B="$HOME/px4-v116-baseline"
A="$HOME/loopsym-px4-116"
if test -f "$A/src/modules/mc_rate_control/ApePitch.hpp"; then
  python3 px4/ape_sitl/prepare.py "$B" "$A" --upgrade --landing || exit 1
  cp px4/ape_sitl/{ApePitch,ApeAdapter,GeneratedApe}.hpp "$A/src/modules/mc_rate_control/"
fi
unset PX4_SIM_SPEED_FACTOR
R="$PWD/results/ape-sitl-touch-$(date +%Y%m%d-%H%M%S)"
LOOPSYM_APE_TUNED=1 LOOPSYM_LAND=stock LOOPSYM_TOUCH_FILTER=0 LOOPSYM_CONTACT_DIR="$R/stock" \
  bash px4/ape_sitl/run.sh "$B" "$A" pitch fly || exit 1
LOOPSYM_APE_TUNED=1 LOOPSYM_LAND=soft LOOPSYM_TOUCH_FILTER=1 LOOPSYM_CONTACT_DIR="$R/both" \
  bash px4/ape_sitl/run.sh "$B" "$A" pitch fly || exit 1
python3 -m tools.analyze_ape_contact --out "$R/contact.csv" --plot "$R/contact.png" "$R/stock" "$R/both"
```

| 설정 | 동작 |
|---|---|
| `LOOPSYM_LAND=stock` 또는 `soft` | 기본 stock. soft는 지면 거리 센서가 없을 때 홈 기준 1.0~0.35 m 구간에서 착륙 속도를 `MPC_LAND_CRWL`까지 줄인다. 평지 전용이며 off·shadow에도 독립적으로 적용된다. |
| `LOOPSYM_TOUCH_FILTER=0` 또는 `1` | 기본 0. 1은 pitch와 고도 조건이 켜졌을 때 하강 중 가속도 충격을 감지해 피치 PID를 잠시 저역 통과시키고 지지 상태에서 피치 적분을 초기화한다. 단독 적용 시 지연된 토크 피크가 관측됐다. 실험할 때는 soft와 함께 사용한다. |
| `LOOPSYM_TOUCH_FILTER=2` | pitch 또는 switch와 고도 조건이 필요하다. soft와 함께 접지 전 0.10 m/s로 감속한다. 착륙 감지 속도 기준은 0.08 m/s이다. 충격 뒤 60 ms 동안 롤 각속도에 비례하는 제동을 점차 줄인다. 두 축을 처음 200 ms 동안 ±0.029로 제한하고 200~320 ms에 원래 PID로 복귀한다. |
| `LOOPSYM_CONTACT_DIR` | 생략하면 기존 비행. 지정하면 비행마다 새 경로에 `flight.ulg`, `px4.log`, `contact.csv`, 첫 메시지와 계측 모델을 저장한다. 빌드의 로거 목록을 잠시 설치하며 기존 파일과 충돌하면 중단한다. 제어기는 이 접촉 기록을 읽지 않는다. |
| `LOOPSYM_GEAR` | 계측 시 기본 rails. pads는 네 점 지지, toe와 heel은 앞과 뒤의 높이에 약 2 mm 차이를 두는 진단용 형상이다. left와 right는 좌우 스키드 높이를 각각 1 mm씩 반대 방향으로 이동시킨다. 원본 모델은 그대로 둔다. |
| `LOOPSYM_FAST=1` | 계측 비행에서만 별도 월드의 실시간 배율을 4로 요청하고 비행 구간을 시뮬레이션 시계로 잰다. 기본은 1배속이다. |

`debug_array` 23~26번은 필터 혼합 비율, 충격 감지에 사용한 기체 z축 가속도(m/s²), 기능 활성 설정, 접촉 뒤 적분 초기화 요청이다. 27~34번은 롤 PID, 롤 전송값, 롤 후보, 롤 APE 동작, 선택한 입력값, 스위치 선택, 롤 적분 초기화, 채널 설정이다. 0번은 필터 전 피치 PID, 2번은 최종 피치 전송 명령이다. APE의 ±0.08 제한은 APE 활성 중에만 적용된다. 접지 시 필터가 만드는 PID 대비 차이는 이보다 클 수 있다. `ape_at_limit_pct`에는 APE 작동 중 한계에 닿은 표본만 분자에 포함한다.

접지 그래프의 0 ms는 Gazebo에서 스키드에 양의 수직력이 처음 기록된 시각이다. 실선은 전송된 토크, 점선은 보정 전 PID다. 착륙 전체의 피크와 늦게 나타나는 피크는 각각 `torque`와 `late_torque` 열에서 확인한다. [비행 결과와 사용 범위](../../docs/ape_sitl_contact.md)를 참고한다.
