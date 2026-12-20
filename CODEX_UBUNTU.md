# Ubuntu Codex 작업 인계서 · Loopsym → PX4 → Gazebo X500

> **후속:** 1~6절은 2026-12-20에 완료됐다. 결과는 [docs/ape_sitl_ubuntu.md](docs/ape_sitl_ubuntu.md), 다음 작업은 [CODEX_APE_SITL_NEXT.md](CODEX_APE_SITL_NEXT.md)를 본다.

**이 문서를 읽은 Codex는 Ubuntu 환경을 먼저 확인하고, 기존 연구 코드를 이어서 빌드·실행·검증한다.** 첫 목표는 기본 PX4와 Loopsym 제어기를 포함한 PX4가 각각 Gazebo X500에서 정상 기동하는지 확인하는 것이다. 이후 시뮬레이션 이륙과 호버링, 동일 조건의 제어기 비교와 ULog 분석까지 진행한다. 계획을 제시한 뒤 실제 실행과 오류 수정도 계속한다.

**범위는 SITL 전용이다.** 실제 비행제어기 연결, 펌웨어 업로드, 실기체 시동과 비행은 제외한다. 기존 PX4 소스와 로컬 수정은 보존한다. Loopsym 작업은 `codex/ape-px4-codegen`에서 이어가며 `main` 병합은 하지 않는다. 진행 상황과 결과는 한국어로 보고한다.

## 1. 시작 위치와 현재 상태

- 저장소는 [sentiery-labs/loopsym](https://github.com/sentiery-labs/loopsym)이다. Windows에서 검증한 코드의 기준 커밋은 [334cdf7](https://github.com/sentiery-labs/loopsym/commit/334cdf79676a6435c6129a55f8bc6eefd8b9b912)이다. 인계 문서와 후속 수정까지 포함하도록 연구 브랜치의 최신 상태를 사용한다.
- 저장소가 이미 있으면 `git status -sb`, `git remote -v`, `git branch -vv`로 확인하고 `git fetch origin` 후 변경을 보존하며 연구 브랜치를 준비한다. 업데이트는 가능한 경우 `git pull --ff-only`로 진행한다. 로컬 작업과 충돌하면 별도 작업 디렉터리를 사용한다.
- 새로 받는 경우에만 다음 두 명령을 실행한다. 이후 명령은 Loopsym 저장소 루트 기준이다.

```bash
git clone --branch codex/ape-px4-codegen https://github.com/sentiery-labs/loopsym.git loopsym-ape
cd loopsym-ape
```

| Windows에서 확인한 항목 | 상태 |
|---|---|
| Loopsym 3축 폐루프, 모터 한계, 롤·피치 우선 할당 | 실행 완료 |
| 블록선도에서 C++14 생성 및 double·float 비교 | 실행 완료 |
| PX4 v1.16.0의 AttitudeControl과 RateControl을 Windows에서 직접 컴파일한 비교 | 실행 완료 |
| 저장소의 기준 모델만으로 비교표 재생성 | 기존 비교표 2개와 일치 |
| 전체 테스트 | 232개 통과, ROS 2의 rclpy가 필요한 1개 제외 |
| PX4 펌웨어 빌드, 실제 uORB 메시지, Gazebo X500 기동과 호버링 | **Ubuntu에서 검증할 항목** |

## 2. 연구 배경과 먼저 읽을 파일

장기 목표는 학생용 웹과 연구용 데스크톱에서 같은 모델을 편집하고, 기체 설계·해석·모델링부터 제어기 설계, C++ 자동 생성, PX4 빌드, SITL, HILS, 실비행까지 연결하는 것이다. 이번 과제는 사용자가 공동 저자로 참여한 [ICAECT 2021 논문](https://doi.org/10.1109/ICAECT49130.2021.9392412)의 APE-DSC와 Super-Twisting 제어기를 대상으로 한다. 모터 포화, 제어할당, 이산 구현이 자세 추종과 외란 억제에 미치는 영향을 조사한다.

1. [기준 모델과 재현 명령](research/ape/README.md), [논문 식과 구현 가정](docs/icaect_2021.md), [모터 포화 결과](docs/motor_study.md), [Windows C++ 비교](docs/ape_cpp.md), [PX4 실행 안내](px4/ape_sitl/README.md)를 읽는다.
2. [자세 모델](loopsym/icaect.py)과 [모터 모델](loopsym/motor_study.py)에서 입력 단위와 피드백을 확인한다. [코드 생성기](loopsym/ape_codegen.py)가 [GeneratedApe.hpp](px4/ape_sitl/GeneratedApe.hpp)를 만든다. 원 식을 바꿀 때는 모델에서 수정하고 헤더를 재생성한다.
3. [ApePitch.hpp](px4/ape_sitl/ApePitch.hpp)의 표본 주기와 제한, [ApeAdapter.hpp](px4/ape_sitl/ApeAdapter.hpp)의 활성 조건과 uORB 신호를 확인한다. [prepare.py](px4/ape_sitl/prepare.py)가 별도 PX4 복제본의 `mc_rate_control`에 연결 코드를 삽입한다. [run.sh](px4/ape_sitl/run.sh)와 [smoke.py](px4/ape_sitl/smoke.py)가 빌드와 기동 검사를 담당한다.

## 3. Ubuntu 환경과 수치 재현

Ubuntu 버전, CPU, RAM, GPU와 드라이버, 디스크 여유, ROS 2, PX4 소스 위치와 버전, Gazebo 및 빌드 도구를 확인한다. ROS 2가 없어도 독립 C++ 비교와 PX4 기본 SITL 준비를 진행한다. 결과 경로가 이미 있으면 새 이름을 선택한다.

```bash
cat /etc/os-release
lscpu
free -h
df -h "$HOME" .
command -v lspci && lspci | grep -Ei 'vga|3d|display'
command -v nvidia-smi && nvidia-smi
command -v ros2 || ls /opt/ros
command -v git python3 g++ make cmake ninja gz
gz sim --versions
git status -sb
git rev-parse HEAD
```

Python 3.10 이상을 사용한다. 기존 Ubuntu용 가상환경이 있으면 재사용한다. 새 환경이 필요하면 아래 첫 줄부터 실행한다.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[dev]'
python -m pytest -q tests/test_ape_codegen.py tests/test_motors.py
python -m loopsym.ape_codegen research/ape/clip.json results/ape-cpp-export --sitl px4/ape_sitl
cmp results/ape-cpp-export/GeneratedApe.hpp px4/ape_sitl/GeneratedApe.hpp
python -m tools.compare_ape_cpp --models research/ape --out results/ape-cpp-replay
```

기준 모델은 [피치 단독](research/ape/pitch_APE.json), [3축 무포화](research/ape/ideal.json), [모터별 독립 제한](research/ape/clip.json), [롤·피치 우선](research/ape/priority.json)이다. 모두 12초, 1 ms RK4 조건이다. 헤더가 다르면 어떤 블록이나 생성 과정이 달라졌는지 확인한다. `run.sh`는 저장소의 헤더를 사용하므로 실험에 적용된 헤더를 확인하고 해시를 기록한다.

Windows의 피치 단독 시험에서 8초 이상 8.5초 미만의 최대 절대 피치 오차는 Loopsym 0.151286°, PX4 라이브러리와 APE 조합은 1 ms에서 0.162145°, 4 ms에서 0.191519°, 기본 PID는 4 ms에서 2.156214°였다. 생성 C++와 Loopsym의 12초 전체 최대 표본 차이는 double 약 0.00000121°, float 약 0.00003895°였다. 이 수치는 재현용 참고값이다. Gazebo의 합격 기준으로 사용하지 않는다.

## 4. 기본 PX4부터 실행

목표 조합은 **PX4 v1.16.0, Gazebo Harmonic, gz_x500**이다. [PX4 개발 환경](https://docs.px4.io/v1.16/en/dev_setup/dev_env_linux_ubuntu)과 [Gazebo 안내](https://docs.px4.io/v1.16/en/sim_gazebo_gz/)를 참고해 누락된 의존성을 준비한다. 시스템 패키지 변경이나 재부팅이 필요하면 영향과 이유를 알린다.

기존 PX4 작업 트리를 그대로 두고 기본 시험용과 제어기 통합용 디렉터리를 분리한다. 아래 변수는 같은 셸에서 유지한다. 이미 깨끗한 v1.16.0 시험용 소스가 있으면 `PX4_BASE`를 그 경로로 지정하고 복제는 생략한다. `PX4_APE`에는 첫 실행 시 존재하지 않는 새 경로를 지정한다.

```bash
PX4_BASE="$HOME/px4-v116-baseline"
PX4_APE="$HOME/loopsym-px4-116"
git clone --branch v1.16.0 --recursive https://github.com/PX4/PX4-Autopilot.git "$PX4_BASE"
git -C "$PX4_BASE" rev-parse HEAD
git -C "$PX4_BASE" submodule status --recursive
HEADLESS=1 make -C "$PX4_BASE" -j2 px4_sitl gz_x500
```

기준 SHA는 `6ea3539157ca358c70a515878b77077af7d4611d`다. 버전이 다르면 원인을 확인한다. PX4 콘솔에서 X500 브리지, 센서 및 자세 갱신을 확인하고 `listener vehicle_attitude -n 2`로 서로 다른 두 표본을 확인한다. `shutdown`으로 종료한 뒤 다음 실험으로 넘어간다. 원본 Git 객체를 공유하는 통합 복제본이 있으므로 기준 소스를 유지한다.

## 5. Loopsym 제어기 통합과 비행 시험

먼저 라이브러리 비교와 비무장 기동 검사를 실행한다. 빌드 오류가 있으면 최초 원인을 찾고 수정한 뒤 재시도한다. 통합 소스 복사본만 고쳤다면 재생성 후에도 수정이 유지되도록 Loopsym 쪽 원본에 반영한다.

```bash
python -m tools.compare_ape_cpp --models research/ape --px4 "$PX4_BASE" --out results/ape-cpp-px4 --plot
bash px4/ape_sitl/run.sh "$PX4_BASE" "$PX4_APE" smoke
```

`smoke`는 `shadow` 모드, 10° 표본의 생성 미분값, X500 브리지, 서로 다른 자세 표본 두 개를 확인한 다음 종료한다. 종료 코드와 `$PX4_APE/build/loopsym-smoke.log`를 함께 확인한다. 이 검사만으로 비행 중 APE 적용이 확인되지는 않는다.

다음 명령에서는 마지막 인자를 표의 순서대로 바꾼다. 각 모드를 별도의 실행으로 진행하고, 로그를 보존한 뒤 이전 실행을 종료한다.

```bash
bash px4/ape_sitl/run.sh "$PX4_BASE" "$PX4_APE" off
```

| 순서 | 모드 | 실행 및 확인할 사항 |
|---|---|---|
| 1 | `off` | 기본 PID로 시뮬레이션 이륙·호버·착륙을 검증하고 기준 ULog를 확보한다. |
| 2 | `shadow` | 같은 시나리오에서 PID 출력을 유지한다. 비행 중 `LOOPSYM_APE pitch` 로그의 `pid`, `raw`, `sent`, `residual`을 확인하고 `sent`가 PID와 같은지 검증한다. |
| 3 | `pitch` | 부호, 축, 단위와 토크 스케일을 확인한 뒤 제한된 피치 명령을 적용한다. 실제 적용 구간, 제한 동작, PID 복귀, 호버 안정성을 확인한다. |

- 피치만 실험 대상으로 연결했다. 롤·요·추력과 PX4 기본 할당기는 유지한다. 기본 PID 대비 허용 변화는 ±0.08, 출력 절대 한계는 1이다. 모드 표시만 보고 적용 여부를 판단하지 않는다. 후보가 반영되지 않으면 착륙 판정, 자세제어 활성 여부, 배터리 스케일, 신호 시각과 자세 범위를 점검한다.
- 정규화 토크 1당 200 rad/s²는 임시 가정이다. 호버 부근의 작은 피치 명령을 이용해 달성 토크 추정값과 각가속도의 부호·이득·지연을 확인한다. 할당 잔차는 모터 추력의 실측값과 구분한다. 응답이 불안정하면 시뮬레이션을 중단하고 원인을 분석한다.
- 논문 기체와 Gazebo X500의 질량, 관성, 모터 모델, 할당기, 센서와 제어 주기가 다르다. 기존 3축 라이브러리 시험에서는 3~8초에 요 오차가 약 59.4°까지 커졌다. 피치 단독과 3축 결과를 분리하고, 초기 상태가 달라진 구간에서 피치 성능만으로 우열을 결론짓지 않는다.

## 6. 분석과 다음 세션에 남길 기록

1. 각 모드에서 같은 기체·월드·초기 상태·목표 피치·외란 시각과 크기를 사용한다. 실제 입력과 제어 주기를 기록한다. 동일한 외란을 재현하지 못하면 비교 가능한 조건과 차이를 명시한다.
2. ULog에서 목표·실제 자세, 각속도, 각가속도, 토크 명령, 할당 잔차, 모터 출력과 착륙 상태를 확인한다. 0.5초 간격 콘솔 출력만으로 고속 제어 응답을 추정하지 않는다. 후보 출력이나 활성 여부가 필요하면 SITL 전용 기록을 추가한다.
3. 최대 절대오차, RMSE, 정착시간, 오버슈트, 제어 입력, 모터 포화율을 비교한다. 단위, 구간, 정착 허용대와 포화 판정 기준을 함께 기록한다. 원본 ULog를 보존하고 CSV, PNG, SVG와 분석 스크립트를 남긴다.
4. 최종 보고에는 실제 실행한 명령, 버전과 커밋, 변경 파일, 단계별 성공 여부, 로그와 그래프 경로를 포함한다. 막힌 단계가 있다면 최초 오류와 시도한 해결책, 다음 실행 명령을 남긴다. 실험 산출물은 로컬에 보존하고 Git에는 필요한 소스와 문서만 포함한다.
