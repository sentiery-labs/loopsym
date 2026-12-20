# ICAECT 2021 쿼드콥터 자세제어 재구현

Ha Le Nhu Ngoc Thanh, Choong Hyun Lee, Sung Kyung Hong의 [Adaptive Perturbation Estimator based Dynamic Control using PID Sliding Manifold for a Quadcopter UAV](https://doi.org/10.1109/ICAECT49130.2021.9392412)에서 제안한 APE-DSC를 Loopsym 블록으로 구성했다. 논문의 식과 공개된 파라미터로 계산한 독립 구현이다. 원 MATLAB 시계열과 비교한 오차는 아직 없다.

## 직접 편집하기

이 프로젝트 루트에서 다음 PowerShell 명령을 실행한다. 별도 환경에서는 Python 3.10 이상에서 `python -m pip install -e ".[examples]"`로 설치하고 아래 경로를 해당 Python으로 바꾼다.

```powershell
.\.venv\Scripts\python.exe -m loopsym --example ape
.\.venv\Scripts\python.exe -m loopsym --example ape3
.\.venv\Scripts\python.exe -m loopsym --example sta
```

- `ape`는 피치 한 축이다. `Controller`를 선택하면 Kp, Ki, Kd, Lambda가 보인다. 더블클릭해서 `Super-Twisting`을 선택하면 k1, k2를 바꿀 수 있다. 그 안에는 부호 함수, 제곱근 항, 부호 적분기와 두 이득이 있다.
- `APE`에서 alpha, beta를 변경한다. `Dynamics`에는 입력계수와 초기각(rad)이 있다. `Disturbance`에 들어가면 전환 시각과 식을 편집할 수 있다.
- `ape3`은 Roll, Pitch, Yaw의 세 서브시스템과 축간 결합을 연결한다. 관성을 바꿀 때는 결합 블록의 관성과 각 축 `Dynamics`의 h를 함께 맞춘다.
- `sta`는 별도 설계한 일반 Super-Twisting 비교군이다. Space로 전체 보기, Esc로 상위 블록 이동, 실행으로 재계산한다.
- `results/icaect/editor.html`과 `attitude.html`에는 실행된 파형이 포함된다. 공유용 파일은 로컬 서버 키를 포함하지 않는다. 파일을 직접 열어 재실행하려면 Pyodide를 내려받을 수 있어야 한다.

```powershell
# 모든 비교 및 검증 결과 생성
.\.venv\Scripts\python.exe -m loopsym.icaect

# 피치 편집기에서 저장한 JSON을 실행해 원본과 분리하여 보관
.\.venv\Scripts\python.exe -m loopsym.icaect --model "$HOME\Downloads\my_ape.json" --out results/icaect-mine
```

기본 폴더가 있으면 자동으로 번호가 붙는다. `--out`은 새 폴더를 받는다. `--model`은 저장된 간격과 블록을 그대로 사용해 모델, 파형 HTML과 `trace.csv`를 만든다. PyFunction을 포함할 수 있으므로 직접 작성했거나 신뢰하는 모델을 사용한다.

## 수식과 전제

| 항목 | 적용 내용 |
|---|---|
| 식 (3)~(6), 표 2 | 롤·피치·요 초기각 10°, 10°, 15°, 목표각 모두 0°. Ixx = Iyy = 0.0119, Izz = 0.0223 kg·m², l = 0.23 m |
| 식 (13), (30) | 추정기 입력은 실제 각속도와 공칭 각가속도. 실제 외란을 추정기에 넣지 않는다 |
| 식 (18)~(21) | e = −θ, s = Kp e + Ki ∫e dt + Kd de/dt, σ = ds/dt + λs |
| 식 (25), (33) | Super-Twisting 항은 k1 √\|σ\| sign(σ) + k2 ∫sign(σ) dt. sign(0) = 0 |
| 표 3 롤·피치 | Kp = 6, Ki = 0.0001, Kd = 0.18, λ = 3.2, k1 = 60, k2 = 5, α = 4000, β = 100000 |
| 표 3 요 | Kp = 5, Ki = 0.0001, Kd = 0.18, λ = 3, k1 = 55, k2 = 6, α = 2800, β = 100000 |

h가 일정하므로 `v = g + hU`로 놓고 `dv/dt = dg/dt + h dU/dt`를 적분한다. 식 (33)의 dg/dt 항이 상쇄되고 `U = (v − g)/h`로 복원된다. 롤·피치의 h는 l/I, 요의 h는 1/Izz이다. U2, U3은 추력 차이(N), U4는 모멘트(N·m)다. 내부 계산은 rad 단위를 사용한다.

**추가 가정**　각도 외 초기 상태는 모두 0이다. 전체 시뮬레이션은 12초, 연속시간 제어기에 고정 간격 RK4 1 ms를 적용했다. 1 ms는 수치 적분 간격이다. 3축 모델은 관성 결합을 포함하고 Ωr = 0으로 가정한다. 공칭 모델은 정확하고 제어입력에 제한이 없으며 위치·고도, 모터 지연, 센서 잡음 및 PX4는 포함하지 않는다.

**두 가지 각가속도 조건**　기본형은 식 (19), (32)의 각가속도를 이상적으로 알 수 있다고 가정한다. 이 값에는 외란의 영향이 즉시 반영된다. `Estimated`는 제어기의 각가속도 입력선을 없애고 σ 계산에 `g + hU + ξ̂`를 쓴 추가 실험이다. 두 조건 모두 APE를 쓴다.

## 외란과 비교군

식 (34), (35)의 외란은 각가속도(rad/s²)에 직접 더한다. t는 시작부터의 시간(초)이다.

| 시간 | 롤·피치 | 요 |
|---|---|---|
| 0 ≤ t < 3 | 0 | 0 |
| 3 ≤ t < 8 | 3 + 2 cos(2πt/3) | 5 + 2 cos(πt/3) |
| 8 ≤ t ≤ 12 | 7 + 5 cos(3πt/4) | 7 + 5 cos(4πt/5) |

일반 비교군은 같은 피치 모델에서 별도 게인을 썼다. PID는 특성다항식 (s + 3.2)²(s + 1)로 Kp = 16.64, Ki = 10.24, Kd = 7.4다. SMC와 STSMC는 표면 −q − 3.2θ, 등가 제어 −3.2q를 쓴다. SMC의 전환 이득은 14, STSMC의 k1, k2는 9, 20이다. 원문 그림 7의 NTSMC, M-STSMC 및 STSMC 세 곡선의 정확한 복원은 보류했다. 비교군의 원본 구현과 게인이 추가로 필요하다. 설정과 제어 권한이 다르므로 이 결과로 기법의 일반적 우열을 주장할 수 없다.

## 결과와 검증

- `attitude.png`와 `attitude.svg`의 04~12는 원문의 그림 번호에 대응하는 제안 기법의 신호다. 동일 조건으로 겹치는 롤·피치 추정값과 슬라이딩 표면은 피치를 대표로 그렸다. `attitude_Roll.csv` 등에는 각 축 값을 별도로 보존한다.
- `pitch_comparison.png`와 `pitch_comparison.svg`는 추가 피치 비교다. 8초 이상 12초 미만의 최대 절대오차는 이상적 각가속도에서 0.15129°, 추정 각가속도에서 0.25039°다. 같은 구간 RMSE는 각각 0.02995°, 0.06313°다.
- `summary.csv`는 각 구간의 시작을 포함하고 끝을 제외한다. 시간 이력에는 마지막 표본도 있다. TV_U는 같은 구간에서 인접 표본 간 제어입력 차이의 절댓값 합이다. 불연속 제어기에서는 적분 간격에 의존한다.
- `grid.csv`에서 1 ms와 0.5 ms 공통 시점의 최대 피치 차이는 약 0.00131°다. 0.25 ms로 분리 적분한 추정기 오차 방정식과의 최대 섭동 추정값 차이는 약 2.42×10⁻⁶ rad/s²다. 계산 환경과 해시는 `manifest.json`에 있다.
- 같은 12초 모델을 로컬 CPython과 Node의 Pyodide로 비교했다. 이 실행에서 단축·3축 모델 전체의 최대 각도 차이는 약 2.16×10⁻⁶°, U2·U3 차이는 약 1.13×10⁻⁴ N 이하였다. sign 전환 부근의 수치 차이를 고려해 채널별로 검사한다.

## 추가 분석 — 모터가 요구 추력을 낼 수 있는가

별도 가정으로 총추력을 U1 = mg = 10.9872 N에 고정했다. 식 (2)와 표 2의 b = 7.73213×10⁻⁶, d = 1.27513×10⁻⁷을 사용한다. 각 모터가 양의 방향으로만 추력을 내고 최대 추력 제한은 없다고 둔다. `Z = U4 b/d`라 두면 홀수 모터의 합은 (U1 − Z)/2, 짝수 모터의 합은 (U1 + Z)/2다. 따라서 필요한 최소 총추력은 다음과 같다.

```text
U1_min = max(2 abs(U2) - Z, 2 abs(U3) + Z)
```

8초 이상 12초 미만의 4,000개 표본 중 1,271개(31.775%)에서 음의 모터 추력이 요구됐다. 최대 U1_min은 10.028초의 16.97 N이다. `allocation.csv`, `allocation_windows.csv` 및 `allocation.svg`에 부호 있는 요청값과 구간별 집계를 담았다.

이는 고정 총추력에서의 사후 검사다. 위 자세 오차는 입력에 제한이 없는 경우의 값이다. [모터 포화 폐루프 실험](motor_study.md)에서는 모터별 한계를 적용한 후 실제로 달성한 입력을 기체와 추정기에 되먹였다.
