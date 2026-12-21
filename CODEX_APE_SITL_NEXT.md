# Codex 후속 인계서 · APE-DSC 피치 리밋 사이클 원인 분리와 보정 (Ubuntu SITL)

> **후속 시험**  [롤·피치 착지 보정과 RC 스위치 전환](docs/ape_sitl_axes.md)에서 Stabilized·Altitude·Position을 유지하며 두 축의 제어기를 따로 선택하는 방법과 반복 비행 결과를 확인할 수 있다.

> **2026-12-21 실행 결과**  [이득·지연 분리와 보정 후 반복 비행](docs/ape_sitl_ubuntu.md#보정-후-반복-비행)을 마쳤다. X500 보정은 `LOOPSYM_APE_TUNED=1`로 켠다. 호버와 재배치는 제안 기준을 충족했다. 이후 [착지 피크의 원인 분리와 추가 보정 시험](docs/ape_sitl_contact.md)도 수행했다. 착륙 옵션은 별도로 켜며 피치각과 착륙 시간 증가를 함께 확인해야 한다. 아래는 실행 전 계획이며, 기존 통합 트리를 갱신할 때는 [현재 실행 안내](px4/ape_sitl/README.md#x500-보정-실험)를 따른다.

**이 문서를 읽은 Codex는 [첫 인계서](CODEX_UBUNTU.md)의 1~6절이 끝난 상태에서 이어서 작업한다.** 목표는 `pitch` 모드의 호버 리밋 사이클 원인을 이득 불일치와 지연으로 분리하는 것이다. 원인을 분리한 뒤 APE를 보정하고, 같은 시나리오로 `off`와 비교한다. 계획을 먼저 짧게 제시하고, 실행과 오류 수정까지 계속 진행한다.

범위와 규칙은 첫 인계서와 같다. **SITL 전용**이며 실기체, 펌웨어 업로드, 실제 시동은 하지 않는다. 브랜치는 `codex/ape-px4-codegen`이고 `main`에는 병합하지 않는다. `~/PX4-Autopilot`은 사용자의 로컬 변경이 있으므로 건드리지 않는다. 보고는 한국어로 한다.

## 1. 현재 상태 (2026-12-20, 커밋 7a53122)

전체 기록은 [docs/ape_sitl_ubuntu.md](docs/ape_sitl_ubuntu.md)에 있다. 먼저 읽는다.

| 항목 | 상태 |
|---|---|
| 수치 재현, PX4 라이브러리 비교 | Windows 값과 일치 |
| 기본 PX4 `~/px4-v116-baseline` (v1.16.0, 6ea3539) gz_x500 기동 | 통과 |
| 통합 트리 `~/loopsym-px4-116` smoke | 통과 |
| `off` / `shadow` / `pitch` 자동 비행 | 셋 다 이륙부터 시동 해제까지 완료 |
| `shadow` 영향 | 전 구간에서 `sent − pid` = 0, 지표가 off와 같음 |
| 토크 → 피치 각가속도 식별 (off와 shadow가 일치) | 이득 **≈153 rad/s²/단위** (코드 가정 200), 지연 **≈28 ms** (7 표본), 상관 0.85 |
| `pitch` 호버 | **7.8 Hz 리밋 사이클**, 시간의 27.6%를 ±0.08 한계에 붙어 있음, APE − PID 평균 −0.058 |

`pitch` 모드의 호버 지표가 크게 나빠졌다. 피치 RMSE는 0.039°에서 0.406°로, 각속도 RMS는 0.27°/s에서 5.27°/s로, 토크 RMS는 0.0003에서 0.0275로 늘었다. 재배치 중 최대 피치 오차는 4.1°에서 2.3°로 줄었다. 착지 순간에는 토크 0.5, 피치 오차 9.7°의 스파이크가 한 번 있었다.

**가설:** [ApePitch.hpp](px4/ape_sitl/ApePitch.hpp)의 관측기는 `nominal = drift + scale·(직전 출력 − 할당 잔차)`를 지연 없이 즉시 반영된다고 가정하고, `scale = 200`을 쓴다. 실제로는 이득이 약 24% 낮고 28 ms 지연이 있다. 진동 주기 128 ms가 지연의 약 4.5배라는 점이 이를 뒷받침한다. 다만 아직 검증되지 않은 가설이다.

## 2. 실행 방법 (이미 갖춰짐)

```bash
cd ~/Projects/px4_simulink/loopsym     # Loopsym 저장소 루트
git switch codex/ape-px4-codegen && git pull --ff-only
B="$HOME/px4-v116-baseline"; A="$HOME/loopsym-px4-116"
bash px4/ape_sitl/run.sh "$B" "$A" smoke          # 빌드와 비무장 기동 검사
bash px4/ape_sitl/run.sh "$B" "$A" pitch fly      # 자동 비행. 마지막 줄에 PASS와 ulog 경로가 나온다
python3 -m tools.analyze_ape_sitl --out results/ape-sitl-<새이름> off=<ulg> pitch=<ulg> ...
```

- `fly` 시나리오는 2.5 m 이륙, 10 s 호버, `DO_REPOSITION`으로 북 3 m(1 m/s), 15 s, 원위치, 15 s, 착륙 순서다. 바꾸지 않아야 기존 결과와 비교할 수 있다. 바꿀 때는 기존 `off` 기준도 다시 비행한다.
- ULog는 `$A/build/px4_sitl_default/rootfs/log/<날짜>/`에 쌓인다. 기존 `off` 기준 로그는 `results/ape-sitl-20261220/off.ulg`다.
- `debug_array`(이름 LOOPSYM)는 250 Hz로 기록된다. 슬롯 순서는 pid, candidate, sent, residual, running, flying, valid, error, accel, dt, limited이다.
- **헤더 동기화:** `run.sh`는 Loopsym의 헤더와 통합 트리의 헤더가 같은지 `cmp`로 검사하고, 다르면 종료한다. `px4/ape_sitl/*.hpp`를 고친 뒤에는 반드시 `cp px4/ape_sitl/{ApePitch,ApeAdapter,GeneratedApe}.hpp "$A/src/modules/mc_rate_control/"`를 실행한다. 통합 트리에서 직접 고치지 않는다. 원본은 항상 Loopsym 쪽이다.

## 3. 이 기계에서 알려진 함정

- `~/.local/bin/cmake`(4.3)가 시스템 CMake 3.22를 가린다. `run.sh`가 `CMAKE_POLICY_VERSION_MINIMUM=3.5`로 처리한다. PX4를 직접 `make`할 때도 이 환경변수를 붙인다.
- PX4 v1.16 SITL의 `listener <topic> -n 2`는 두 번째 표본을 받지 못한다. `-n 1`을 반복해서 쓴다.
- PX4 `shutdown` 후에도 `gz sim`이 남을 수 있다. `pgrep -af '[g]z sim'`으로 확인하고 PID로 종료한다. `pkill -f 'gz sim'`은 자기 셸까지 죽이므로 쓰지 않는다.
- `make -j`와 함께 나오는 `ninja: error: Could not initialize jobserver`는 무해하다.
- 시뮬레이터는 한 번에 하나만 띄운다. UDP 14540과 GZ 포트가 겹친다.

## 4. 작업 순서

각 실험은 별도 실행으로 진행한다. 실험마다 ULog와 `metrics.csv`, 그래프를 새 결과 경로에 남긴다.

1. **스케일을 설정 가능하게 만든다.** `ApePitch::scale`을 상수에서 멤버로 바꾸고, `ApeAdapter::init`에서 환경변수 `LOOPSYM_APE_SCALE`(기본 200)로 설정한다. 지연 표본 수 `LOOPSYM_APE_DELAY`(기본 0)도 같은 방식으로 받는다. 그래야 재빌드 없이 여러 값을 시험할 수 있다. `PX4_SIM_MODEL`처럼 `run.sh`에서 export하면 PX4 프로세스로 전달된다. [test_pitch.cpp](px4/ape_sitl/test_pitch.cpp)의 `200.f` 플랜트는 그대로 두고, 기본값에서 결과가 바뀌지 않는지 확인한다.
2. **이득만 보정:** `LOOPSYM_APE_SCALE=153`으로 `pitch fly`를 실행한다. 리밋 사이클의 주파수, 진폭, 한계 도달 비율이 어떻게 바뀌는지 기록한다.
3. **지연 반영:** 관측기의 `nominal`에 쓰는 `직전 출력 − 잔차`를 N 표본 전 값으로 바꾼다. 링 버퍼를 쓰고, N=7이 28 ms다. 지연값은 `LOOPSYM_APE_DELAY`로 받는다. scale 153과 함께 N = 0, 4, 7, 10을 비교한다. 지연 보상 대신 관측기 이득이나 대역을 낮추는 쪽이 낫다면, 원 식은 [loopsym/icaect.py](loopsym/icaect.py) 모델에서 고치고 `python -m loopsym.ape_codegen research/ape/clip.json results/<새이름> --sitl px4/ape_sitl`로 헤더를 다시 생성한다. 이 경우 `tests/test_ape_codegen.py`와 3절 수치 재현이 어떻게 달라지는지 함께 보고한다.
4. **편향 확인:** APE − PID의 평균 −0.058이 보정 뒤에도 남는지 본다. 남으면 초기화(`_x.v = drift + scale·pid`), `drift` 항의 관성값(X500 base 0.0217 / 0.04), 할당 잔차의 부호를 차례로 점검한다.
5. **착지 스파이크:** `flying` 게이트가 꺼지는 시각과 토크 0.5 스파이크의 순서를 `debug_array`와 `vehicle_land_detected`로 확인한다. APE 상태나 PID 적분 와인드업이 원인이면 게이트를 보수적으로 조정한다. 예를 들어 `maybe_landed` 이전에 감쇠하는 방식이 있다.
6. 가장 좋은 설정으로 `off`, `shadow`, `pitch`를 다시 비행해 최종 비교표를 만든다. 같은 설정으로 2회 반복해 재현성을 확인한다.

## 5. 판단 기준 (제안. 결과를 보고 근거와 함께 조정 가능)

- **리밋 사이클 해소:** 호버 구간에서 `ape_at_limit_pct` < 5%, 토크 RMS가 off의 3배 이하, 토크 스펙트럼에 뚜렷한 피크가 없어야 한다.
- **성능:** 재배치 구간의 최대 피치 오차가 off보다 작아야 하고, 호버 피치 RMSE가 off의 1.5배 이하여야 한다.
- **안전:** 모든 구간에서 모터 포화 0%, 착지 스파이크가 없어야 한다. 응답이 발산하면 즉시 `shutdown`하고 원인을 분석한 뒤 다음 단계로 넘어간다.
- 논문 기체와 X500은 다르다. 이 기준은 SITL 비교용이며, 알고리즘의 일반적 우열 판단에 쓰지 않는다.

## 6. 남길 기록

- [docs/ape_sitl_ubuntu.md](docs/ape_sitl_ubuntu.md)에 절을 추가한다. 실험별 설정(scale, delay, 커밋, 헤더 sha256), 지표표, 그래프 경로, 결론을 적는다.
- 실행한 명령, 단계별 성공 여부, 막힌 단계의 최초 오류와 시도한 해결책, 다음 실행 명령을 남긴다.
- `results/ape-sitl*/`는 `.gitignore`에 포함되어 있다. Git에는 소스와 문서만 커밋한다. 커밋 메시지는 한국어로 쓰고, 이 브랜치에 push한다.
