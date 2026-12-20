# Loopsym APE-DSC의 C++ 생성과 PX4 제어 라이브러리 비교

## 실행 범위

3축 블록선도의 연결과 마스크 파라미터를 읽어 C++14 제어 함수와 독립 실행 기체 모델을 생성했다. 같은 `generated::pitch` 함수를 두 경로에서 사용한다.

- 수치 검증에서는 Loopsym과 C++ 모두 1 ms RK4로 기체와 제어기의 연속 상태 24개를 함께 적분했다. 각 단계마다 할당 후의 실제 입력을 외란 추정기에 넣었다. 외란은 3초와 8초에 바뀌며 RK4 마지막 단계까지 구간 시작의 Step 값을 유지했다.
- 제어 라이브러리 시험에서는 Windows에서 PX4 v1.16.0 [AttitudeControl](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/mc_att_control/AttitudeControl/AttitudeControl.cpp)과 [RateControl](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/lib/rate_control/rate_control.cpp)을 컴파일했다. 생성한 기체 모델에 1 ms 또는 4 ms 주기로 정규화 명령을 전달하고 다음 표본까지 유지했다. 자세 목표는 0°, 초기 피치는 10°이다. 기체는 두 경우 모두 1 ms RK4로 계산했다.

측정값은 Windows에서 실행한 결과다. PX4 펌웨어의 스케줄러, uORB, 실제 PX4 제어할당기, 센서, Gazebo X500은 이 시험에 포함하지 않았다. Ubuntu에서 실행하는 [SITL 절차](../px4/ape_sitl/README.md)를 따로 제공한다.

## 피치 단독 비교

기존 `results/icaect/pitch_APE.csv`의 표본 12,001개와 비교했다. 3축 이상 입력 모델의 롤과 요 초기각 및 외란을 0으로 두어 피치축을 분리했다. 모든 제어기 시험에서 다른 두 축의 자세가 0° 근처에 머무르는지 검사했다. 아래 구간은 8초 이상 8.5초 미만이다.

| 방식 | 최대 절대 피치 | 피치 RMSE | Loopsym 대비 최대 표본 차이 |
|---|---:|---:|---:|
| Loopsym 연속 모델 | 0.151286° | 0.082760° | 기준 |
| 생성 C++ RK4 double | 0.151286° | 0.082760° | 1.32×10⁻¹⁶° |
| 생성 C++ RK4 float | 0.151286° | 0.082760° | 8.82×10⁻⁷° |
| PX4 라이브러리 + APE 1 ms | 0.162145° | 0.090672° | 0.011788° |
| PX4 라이브러리 + APE 4 ms | 0.191519° | 0.106619° | 0.040725° |
| PX4 라이브러리 PID 4 ms | 2.156214° | 1.666960° | 2.091078° |

12초 전체에서 C++ RK4 피치의 최대 표본 차이는 double 0.00000121°, float 0.00003895°였다. 동일 시각의 각도 차이와 각 실험의 최대 각도 차이는 서로 다른 지표다. PID는 초기 복귀가 빨랐고 4 ms APE는 강한 외란 직후 최대오차가 작았다. PID를 이 논문 기체에 맞게 재조정하지 않았으므로 알고리즘의 전반적인 우열 판단에는 추가 실험이 필요하다.

## 3축 모터 포화

[기존 모터 실험](motor_study.md)과 같은 조건이다. 독립 제한의 8~8.5초 피치 최대오차는 Loopsym 9.524371°, 생성 C++ double 9.524371°, float 9.523788°다. 이 구간에서 float의 동일 시각 피치 최대 차이는 0.001560°였다. 롤·피치 우선 모델의 최대오차는 각각 0.151286°, 0.151286°, 0.151239°다.

PX4 라이브러리와 결합한 3축 실험에서는 롤과 요를 PX4 기본 제어기가 제어한다. 4 ms 주기에서 3~8초 요 오차가 약 59.4°까지 커졌다. 따라서 8초 시점의 초기조건이 이미 다르다. 이 경우의 피치 값만으로 독립 제한의 성능이 개선됐다고 단정할 수 없다. 소각도 근사 범위를 넘어간 출력은 수치 진단용이다. 실제 비행 성능을 판단할 때는 요 토크 스케일 확인과 자세 추정 및 할당기를 포함하는 SITL 시험이 우선이다.

## 적용한 가정

- 기본 [자세 파라미터](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/mc_att_control/mc_att_control_params.c)와 [각속도 파라미터](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/mc_rate_control/mc_rate_control_params.c)를 사용했다. 각가속도는 연속 두 표본의 각속도 차이로 계산했다. 호스트 실행용 헤더 두 개가 플랫폼 수학 상수와 상태 메시지 형식을 제공한다.
- 롤·피치는 정규화 단위당 200 rad/s², 요는 논문 기체의 호버 총추력 기준 8.125264 rad/s²를 가정했다. X500 실측 이득은 확보하지 않았다. 3축 할당은 Loopsym 모델에서 수행하며 잔차를 다음 제어 표본에 반영한다.
- 피치 APE 후보는 첫 표본에서 PID 출력으로 초기화한다. 내부 상태 적분에는 최대 0.5 ms 전진 오일러를 사용한다. 유효 조건에서 기본 PID 대비 ±0.08, 절대값 1 이내로 제한한다. 따라서 연속 모델과 제어 라이브러리의 차이에는 초기화, 표본 유지, 각가속도 추정, 적분법, 출력 제한의 영향이 모두 들어 있다.
- 3축 실험은 블록선도에 포함된 적분기, 상수, Gain, Sum, Step, Saturation 및 스칼라 산술 PyFunction 하위 집합을 지원한다. Step 시각은 격자에 맞아야 한다. APE와 Controller의 6개 상태 및 인터페이스를 유지해야 하며 지원하지 않는 식은 생성을 중단한다. 모델 로더는 Python 함수를 컴파일하므로 신뢰하는 모델만 사용한다.

## 재현

[Ubuntu 시작 안내](../research/ape/README.md)의 기준 모델을 쓰면 기존 CSV가 없어도 `python -m tools.compare_ape_cpp --models research/ape --out results/ape-cpp-replay`로 수치 검증을 실행할 수 있다.

프로젝트 루트에서 실행한다. 이미 결과가 있으면 새 출력 경로를 지정한다. 기존 기록이 없을 때는 `python -m loopsym.icaect`, `python -m loopsym.motor_study`를 먼저 실행해 기준 기록을 준비한다.

```powershell
.\.venv\Scripts\python.exe -m loopsym.ape_codegen results/motors/clip.json results/ape-cpp-export --sitl px4/ape_sitl
.\.venv\Scripts\python.exe -m tools.compare_ape_cpp --px4 <PX4-v1.16.0-경로> --out results/ape-cpp-repeat --plot
```

`--px4`를 생략하면 독립 C++ 수치 검증만 수행한다. `--plot`에는 PX4 소스, NumPy, Matplotlib가 필요하다. 비교 실행은 저장된 PX4 헤더가 현재 모델의 생성 결과와 동일한지 먼저 확인한다. 표에 해당하는 원본 데이터는 `results/ape-cpp/comparison.csv`에, 이탈 시각과 PID 대비 출력 차이는 `diagnostics.csv`에 기록한다. `manifest.json`은 컴파일러와 소스 및 결과의 해시를 담는다.
