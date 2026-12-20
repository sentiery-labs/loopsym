# Ubuntu에서 APE-DSC 연구 이어가기

여기에는 Windows에서 Loopsym과 생성 C++를 비교할 때 사용한 12초, 1 ms RK4 모델을 저장했다. 저장소 루트에서 아래 명령을 실행한다. 기존 CSV와 Windows 빌드 폴더 없이 시작할 수 있다.

| 기준 모델 | 용도 |
|---|---|
| [pitch_APE.json](pitch_APE.json) | ICAECT 2021 피치 단독 응답의 기준 |
| [ideal.json](ideal.json) | 3축 결합, 모터 제한 없음 |
| [clip.json](clip.json) | 모터별 0~5.4936 N 독립 제한, C++ 및 PX4 헤더 생성 기준 |
| [priority.json](priority.json) | 같은 추력 범위에서 총추력 유지, 롤·피치 우선 할당 |

## 1. 소스와 기준 모델 확인

새 디렉터리에 복제한다. Ubuntu에 Python 3.10 이상, venv, Git, g++가 필요하다.

```bash
git clone --branch codex/ape-px4-codegen https://github.com/sentiery-labs/loopsym.git loopsym-ape
cd loopsym-ape
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[dev]'
python -m pytest -q tests/test_ape_codegen.py tests/test_motors.py
```

데스크톱에서 블록을 확인하려면 `python -m loopsym research/ape/clip.json`을 실행한다. 편집한 모델은 다른 이름으로 저장하면 기준 모델을 보존할 수 있다.

## 2. C++ 생성 및 확인

```bash
python -m loopsym.ape_codegen research/ape/clip.json results/ape-cpp-export --sitl px4/ape_sitl
cmp results/ape-cpp-export/GeneratedApe.hpp px4/ape_sitl/GeneratedApe.hpp
g++ -std=c++14 -O2 -ffp-contract=off results/ape-cpp-export/closed_loop.cpp -o results/ape-cpp-export/closed_loop
results/ape-cpp-export/closed_loop > results/ape-cpp-export/double.csv
```

`cmp`가 출력 없이 성공하면 생성한 제어기와 저장된 PX4 헤더가 일치한다. 편집한 모델로 재생성하면 달라질 수 있다. 거듭 실행할 때는 새 출력 경로를 지정한다.

## 3. 4개 기준 모델 재생과 수치 비교

PX4가 없어도 아래 명령으로 Loopsym과 C++의 double 및 float 응답을 비교할 수 있다.

```bash
python -m tools.compare_ape_cpp --models research/ape --out results/ape-cpp-replay
```

PX4-Autopilot v1.16.0 소스가 있으면 다음 명령으로 PX4의 자세 및 각속도 제어 라이브러리 비교도 실행한다. 소스 경로는 설치 위치에 맞춘다.

```bash
python -m tools.compare_ape_cpp --models research/ape --px4 "$HOME/PX4-Autopilot" --out results/ape-cpp-px4 --plot
```

출력 폴더의 `refs/`에는 새로 계산한 Loopsym 각도 기록이, `comparison.csv`와 `diagnostics.csv`에는 비교 지표가 남는다. 그래프는 `pitch.png`와 `pitch.svg`로 저장된다. [Windows 비교 결과와 시험 가정](../../docs/ape_cpp.md)도 참고한다.

## 4. PX4 펌웨어와 Gazebo 확인

[PX4 준비 및 실행 안내](../../px4/ape_sitl/README.md)에 따라 Ubuntu의 개발 환경과 Gazebo Harmonic을 준비한다. 아래 명령은 저장소에 포함한 헤더로 별도 실험 디렉터리에서 X500을 시동하고, 프로펠러를 구동하지 않은 채 자세 메시지 수신을 확인한다.

```bash
bash px4/ape_sitl/run.sh "$HOME/PX4-Autopilot" "$HOME/loopsym-px4-116" smoke
```

성공 시 실험 디렉터리의 `build/loopsym-smoke.log`에 로그가 남는다. 비행 중 응답 비교는 후속 단계다. Loopsym의 3축 모터 할당은 독립 시뮬레이션에서만 쓰이며, PX4에는 피치 제어 함수만 연결하고 기본 할당기를 유지한다. 정규화 토크 이득은 추가 식별이 필요하다. 이 코드는 SITL 실험용이다.
