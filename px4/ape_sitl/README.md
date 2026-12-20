# PX4 Gazebo X500 피치 제어 실험

이 디렉터리는 PX4-Autopilot v1.16.0의 `mc_rate_control`에 피치 전용 실험을 추가한다. X500의 호버 부근에서 PID와 APE-DSC 후보 출력을 비교하려는 목적이다. 데스크톱에서 수행한 3축 모터 포화 실험과 기체, 제어 주기, 할당기가 다르다. 실제 기체용 검증은 하지 않았다.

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

`smoke`의 확인 로그는 실험 디렉터리의 `build/loopsym-smoke.log`에 남는다. 성공해도 비행 중 제어 성능은 따로 검증해야 한다. 다른 세 모드는 PX4 콘솔을 유지한다. 네 번째 인자로 `fly`를 주면 `flight.py`가 같은 시나리오(2.5 m 이륙, 10 s 호버, `DO_REPOSITION`으로 북 3 m·1 m/s, 15 s, 원위치, 15 s, 착륙)를 자동 비행하고 종료한다. 이때 `SDLOG_PROFILE=57`(기본, 시스템 식별, 고속, 디버그)로 250 Hz 토크·각속도와 `debug_array`(LOOPSYM, 슬롯 설명은 `ApeAdapter.hpp`)를 ULog에 남긴다. 분석은 `python -m tools.analyze_ape_sitl --out <새 경로> off=<ulg> shadow=<ulg> pitch=<ulg>`. 환경 변수 `LOOPSYM_APE_MODE`가 없으면 실험은 꺼진다. CMake는 `px4_sitl_default`에만 코드를 포함한다.

```bash
bash run.sh "$HOME/PX4-Autopilot" "$HOME/loopsym-px4-116" shadow
```

시뮬레이션 중 조건이 성립하면 0.5초마다 `LOOPSYM_APE pitch` 뒤에 기본 PID, 원 후보, 전송값, 할당 잔차를 기록한다. 먼저 `off`와 `shadow`에서 동일 시나리오의 피치 응답, 각가속도, 제어할당 잔차를 비교한다. 정규화 스케일과 부호를 식별한 뒤 `pitch` 효과를 평가한다.

## 구현 경계

- [PX4 제어 루프](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/mc_rate_control/MulticopterRateControl.cpp)가 기본 각속도 PID를 계산한 직후 피치 토크만 선택한다. 롤, 요, 추력 및 PX4 제어할당기는 그대로 유지한다.
- `ApeAdapter.hpp`는 목표·측정 자세의 피치 차, 동체 각속도, 각가속도를 사용한다. 착륙, 자세제어 비활성, 배터리 스케일 활성, 오래된 신호, 허용 자세 범위 이탈 등에서는 PID를 유지하고 실험 상태를 초기화한다.
- `ApePitch.hpp`는 기준 자세를 각 표본 내에서 일정하다고 가정하고 최대 0.5 ms 간격의 전진 오일러로 내부 상태를 적분한다. 직전 명령에서 최신 `unallocated_torque[1]`을 뺀 값을 관측기에 사용한다. 시각이 정확히 일치하지 않을 수 있고 모터 동특성이 빠져 있는 추정값이다.
- 제어 입력은 PX4 정규화 토크다. 1 단위당 200 rad/s²는 호버 부근의 임시 가정이다. [X500 모델](https://github.com/PX4/PX4-gazebo-models/blob/e05f4312d3f28aa621157610584a4870406cb6d3/models/x500_base/model.sdf)의 동체 관성을 사용하지만 전체 관성과 실제 전달 이득은 따로 식별해야 한다.
- Windows에서 C++ 코어와 모의 메시지 연결을 시험할 수 있다. 실제 PX4 빌드와 Gazebo 실행 판정에는 Ubuntu의 `smoke` 결과가 필요하다.
