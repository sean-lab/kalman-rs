# kalman-rs

[English](#english) · [한국어](#한국어)

<a id="english"></a>

## English

A Rust crate for learning the Kalman filter, from a one-dimensional filter to EKF, UKF, IMM and the RTS smoother, with eleven examples and a browser-based radar tracking simulation.

- Try the radar app's 2D screens in your browser, nothing to install: https://sanghyunpark.pages.dev/apps/kalman-radar/ (Korean: `?lang=ko`, Japanese: `?lang=ja`)
- Write-up: https://sanghyunpark.pages.dev/blog/kalman-filter-in-rust/
- Video: https://youtu.be/kG9YMmwSL6Y

### Layout

| Path | Contents |
|---|---|
| `src/kalman1d.rs` | One-dimensional (scalar) Kalman filter `Kalman1D` |
| `src/kalman.rs` | Matrix Kalman filter `KalmanFilter<N, M>` (const generics, nalgebra) |
| `src/ekf.rs` | Extended Kalman filter `ExtendedKalmanFilter<N, M>` (Jacobian linearization) |
| `src/imm.rs` | IMM filter `Imm<N, M, K>`: runs several motion models together to track maneuvering targets |
| `src/ukf.rs` | Unscented Kalman filter `UnscentedKalmanFilter<N, M>`: handles nonlinear models with sigma points, no Jacobians |
| `src/consistency.rs` | Residual checks: NIS and chi-square bounds to test the Q and R tuning |
| `src/smoother.rs` | RTS smoother: revises past estimates using measurements that arrived later |
| `src/adaptive.rs` | Adaptive tuning `NisAdaptiveScale`: scales Q from a windowed NIS average |
| `examples/constant.rs` | Example 1: estimating a constant voltage |
| `examples/tracking.rs` | Example 2: 2D constant-velocity tracking (measures position only, also estimates velocity) |
| `examples/tuning.rs` | Example 3: how the filter behaves for different Q |
| `examples/radar.rs` | Example 4: radar (range and bearing) tracking with an EKF |
| `examples/radar3d.rs` | Example 5: 3D radar (range, bearing, elevation) tracking, including altitude |
| `examples/rate_model.rs` | Example 6: adding a rate-of-change state to a temperature model |
| `examples/ukf_vs_ekf.rs` | Example 7: EKF vs. UKF (300 runs) |
| `examples/nis.rs` | Example 8: checking Q and R with the residual (NIS) |
| `examples/control.rs` | Example 9: control input B·u |
| `examples/smoother.rs` | Example 10: RTS smoother and a measurement gap |
| `examples/adaptive.rs` | Example 11: NIS-based adaptive Q vs. fixed Q vs. IMM (300 runs) |
| `radar-app/` | Radar app: the same multi-target tracker behind a mechanically scanned radar and an AESA radar |
| `radar-web/` | WebAssembly entry point that runs the radar app's simulation in the browser (the 2D screens, published as a static web app) |
| `plots/` | SVG plots written by the examples |

### Running

```sh
cargo test --workspace          # 46 unit tests
cargo run --example constant    # plots/01_constant.svg
cargo run --example tracking    # plots/02_tracking.svg
cargo run --example tuning      # plots/03_tuning.svg
cargo run --example radar       # plots/04_radar.svg
cargo run --example radar3d     # plots/05_radar3d.svg
cargo run --example rate_model  # plots/06_rate_model.svg
cargo run --release --example ukf_vs_ekf   # plots/07_ukf_vs_ekf.svg
cargo run --example nis         # plots/08_nis.svg
cargo run --example control     # plots/09_control.svg
cargo run --example smoother    # plots/10_smoother.svg
cargo run --release --example adaptive     # plots/11_adaptive.svg
```

#### Radar app

```sh
cargo run -p radar_app --release                   # open http://127.0.0.1:8080 in a browser
cargo run -p radar_app --release -- --report 900   # run 900 s headless and print errors for 2 radars × 2 filters
cargo run -p radar_app --release -- --report-intercept 300   # detection and confirmation ranges over 300 approach runs
cargo run -p radar_app --release -- --report-multi 300       # 300 multi-target runs: mechanical TWS, mechanical STT, AESA
```

- `/` : mechanical radar vs. AESA radar. The "Filter" button switches between a constant-velocity EKF and an IMM (straight + left turn + right turn). Two scopes, the processing steps for the selected target (predict → measure → associate → update), and 60 s of uncertainty and error history.
- `/intercept` : approaching-target detection. An old F-16 with a mechanical radar and an F-35 with an AESA radar each detect and track an incoming Su-35. Speed and restart controls; a new run starts when one ends. All performance figures are illustrative assumptions.
- `/multi` : multi-target scene. Three radars watch four targets: a mechanical radar that keeps scanning while tracking (TWS), one that locks its antenna on the first track (STT), and an AESA that interleaves search and track beams. Detection and tracking only; no intercept or engagement.
- `/cinematic` : a 53-second replay of one approach run (seed 2031) with 3D camera moves. A Su-35 approaches, the F-16 scans alone and detects nothing, then an F-35 joins and detects it first. Hover to show the playback bar. `--timeline-seed 7` replays another run. If glTF models are present in `radar-app/assets/models/` they are used; otherwise simple shapes are drawn.
- `/cinematic2` : a 38-second part 2 replaying one multi-target run (seed 2031). `--timeline2-seed` picks another run.
- Add `?lang=en` to either cinematic URL for English captions and labels. The 2D screens (`/`, `/classic`, `/intercept`, `/multi`) are in English by default; add `?lang=ko` for Korean or `?lang=ja` for Japanese, or use the switch at the right end of the header. The four screens are tabs on one page (`/?view=intercept` and so on; the old addresses still work): switching keeps each screen where you left it, the hidden ones pause, and the comparison and single-radar screens show the same simulated sky. Each screen has explanation cards below it (what a constant-velocity EKF and an IMM are, how to read the scopes, charts and numbers).
- The 2D screens are also published as a static web app: `.github/workflows/release.yml` compiles `radar-web` to WebAssembly, checks the four screens in headless Chrome (`radar-web/smoke.py`) and attaches `kalman-radar-<tag>.tar.gz` to the release. Run it from the Actions tab with a `tag`, or push a `v*` tag.
- `/classic` : 2D PPI and 3D view of a single mechanical radar.
- Options: `--port 9000`, `--seed 7`.

Two radars × two filters, four combinations in all, track the same targets at once. Both radars have the same measurement accuracy and differ only in how they steer their beams. The AESA is simplified to see 360°.

Example noise uses fixed seeds, so every run gives the same result. Open the SVG files in a browser.

### Usage

```rust
use kalman_rs::Kalman1D;

let mut kf = Kalman1D::new(0.0, 1.0, 1e-5, 0.16); // x0, P0, Q, R
for z in [5.1, 4.8, 5.3] {
    kf.predict();
    kf.update(z);
}
println!("{:.3} ± {:.3}", kf.x, kf.p.sqrt());
```

### 3D models and licenses

The three aircraft models in `radar-app/assets/models/` are by bohmerang (https://sketchfab.com/bohmerang) and licensed CC BY-NC-SA 4.0:
"F-16 Fighting Falcon - Fighter Jet - Free", "F-35 Lightning II - Fighter Jet - Free", "Sukhoi Su-35 - Fighter Jet - Free".
Textures were reduced from 4096 to 2048 pixels. Credit is required, commercial use is not allowed, and modified versions must use the same license.
The original notices are in each folder's `license.txt`. `radar-app/assets/vendor/three/` is three.js (MIT license).

<a id="한국어"></a>

## 한국어

칼만 필터를 이해하기 위한 Rust 학습용 크레이트다. 1차원 필터부터 EKF, UKF, IMM, RTS 스무더까지 다루고, 예제 11개와 브라우저에서 보는 레이더 추적 시뮬레이션이 있다.

- 레이더 앱의 2D 화면은 설치 없이 브라우저에서 바로 실행할 수 있다: https://sanghyunpark.pages.dev/apps/kalman-radar/?lang=ko (일본어: `?lang=ja`)
- 설명 글: https://sanghyunpark.pages.dev/ko/blog/kalman-filter-in-rust/
- 영상: https://youtu.be/NVGFC5CyChA

### 구조

| 경로 | 내용 |
|---|---|
| `src/kalman1d.rs` | 1차원(스칼라) 칼만 필터 `Kalman1D` |
| `src/kalman.rs` | 행렬 칼만 필터 `KalmanFilter<N, M>` (const 제네릭, nalgebra) |
| `src/ekf.rs` | 확장 칼만 필터 `ExtendedKalmanFilter<N, M>` (야코비안 선형화) |
| `src/imm.rs` | IMM 필터 `Imm<N, M, K>`: 운동 모델 여러 개를 함께 실행해 기동 표적을 추적 |
| `src/ukf.rs` | 무향 칼만 필터 `UnscentedKalmanFilter<N, M>`: 야코비안 없이 시그마 점으로 비선형 모델 처리 |
| `src/consistency.rs` | 잔차 검증: NIS와 카이제곱 구간으로 Q, R 튜닝 점검 |
| `src/smoother.rs` | RTS 스무더: 뒤에 들어온 측정값까지 써서 지나간 추정을 고친다 |
| `src/adaptive.rs` | 적응형 튜닝 `NisAdaptiveScale`: NIS 창 평균으로 Q의 배율을 조정 |
| `examples/constant.rs` | 예제 1: 일정한 전압 추정 |
| `examples/tracking.rs` | 예제 2: 2차원 등속 추적 (위치만 측정, 속도까지 추정) |
| `examples/tuning.rs` | 예제 3: Q 값에 따른 동작 비교 |
| `examples/radar.rs` | 예제 4: 레이더(거리·방위각) 추적, EKF |
| `examples/radar3d.rs` | 예제 5: 3차원 레이더(거리·방위각·고각) 추적, 고도 포함 |
| `examples/rate_model.rs` | 예제 6: 온도 추정에 변화율 상태 추가 (모델 개선) |
| `examples/ukf_vs_ekf.rs` | 예제 7: EKF와 UKF 비교 (300회 반복) |
| `examples/nis.rs` | 예제 8: 잔차(NIS)로 Q, R 검증 |
| `examples/control.rs` | 예제 9: 제어 입력 B·u |
| `examples/smoother.rs` | 예제 10: RTS 스무더와 측정 공백 |
| `examples/adaptive.rs` | 예제 11: NIS 기반 적응형 Q, 고정 Q, IMM 비교 (300회 반복) |
| `radar-app/` | 레이더 앱: 기계식 레이더와 AESA 레이더 뒤에 같은 다중 표적 추적기를 붙여 비교 |
| `radar-web/` | 레이더 앱의 시뮬레이션을 브라우저에서 돌리는 WebAssembly 진입점 (2D 화면을 정적 웹앱으로 배포) |
| `plots/` | 예제가 만드는 SVG 그래프 |

### 실행

```sh
cargo test --workspace          # 단위 테스트 46개
cargo run --example constant    # plots/01_constant.svg
cargo run --example tracking    # plots/02_tracking.svg
cargo run --example tuning      # plots/03_tuning.svg
cargo run --example radar       # plots/04_radar.svg
cargo run --example radar3d     # plots/05_radar3d.svg
cargo run --example rate_model  # plots/06_rate_model.svg
cargo run --release --example ukf_vs_ekf   # plots/07_ukf_vs_ekf.svg
cargo run --example nis         # plots/08_nis.svg
cargo run --example control     # plots/09_control.svg
cargo run --example smoother    # plots/10_smoother.svg
cargo run --release --example adaptive     # plots/11_adaptive.svg
```

#### 레이더 앱

```sh
cargo run -p radar_app --release                   # 브라우저에서 http://127.0.0.1:8080
cargo run -p radar_app --release -- --report 900   # 화면 없이 900초 실행하고 레이더 2종 × 필터 2종 오차 출력
cargo run -p radar_app --release -- --report-intercept 300   # 접근 표적 장면 300회의 탐지·확정 거리 출력
cargo run -p radar_app --release -- --report-multi 300       # 다중 표적 장면 300회: 기계식 TWS, 기계식 STT, AESA 비교
```

- `/` : 기계식 레이더와 AESA 레이더 비교 화면. 위쪽 "필터" 버튼으로 등속 EKF와 IMM(직선 + 좌선회 + 우선회)을 바꿔 볼 수 있다. 스코프 두 개, 선택한 표적의 처리 과정(예측 → 측정 → 연관 → 보정), 불확실성과 오차의 60초 기록이 나온다.
- `/intercept` : 접근 표적 탐지 애니메이션. 다가오는 Su-35를 구형 F-16의 기계식 레이더와 F-35의 AESA 레이더가 각각 탐지·추적한다. 배속 조절과 다시 시작 버튼이 있고, 회차가 끝나면 자동으로 다음 회가 시작된다. 성능 수치는 설명용 가정값이다.
- `/multi` : 다중 표적 장면. 표적 네 대를 레이더 세 대가 본다. 기계식 레이더가 구역을 계속 스캔하며 추적하는 방식(TWS), 첫 트랙에 안테나를 고정하는 방식(STT), 탐색과 추적 빔을 번갈아 보내는 AESA를 나란히 비교한다. 요격이나 교전은 다루지 않고 탐지와 추적만 다룬다.
- `/cinematic` : 접근 표적 장면 한 회(시드 2031)를 3D 카메라 연출로 재생하는 53초짜리 1부. Su-35가 다가오고, F-16이 혼자 스캔하지만 탐지하지 못하고, F-35가 합류해 먼저 탐지한다. 마우스를 올리면 재생 막대가 나온다. `--timeline-seed 7`로 다른 회차를 재생할 수 있다. `radar-app/assets/models/`에 3D 모형(glTF)이 있으면 그것으로 그리고, 없으면 단순한 모형으로 그린다.
- `/cinematic2` : 다중 표적 장면 한 회(시드 2031)를 재생하는 38초짜리 2부. `--timeline2-seed`로 회차를 바꾼다.
- 두 시네마틱 화면은 주소에 `?lang=en`을 붙이면 자막과 화면 글자가 영어로 나온다.
- 2D 화면(`/`, `/classic`, `/intercept`, `/multi`)은 영어가 기본이고, 주소에 `?lang=ko`를 붙이면 한국어, `?lang=ja`를 붙이면 일본어로 나온다. 머리글 오른쪽 끝의 언어 전환으로도 바꿀 수 있다. 네 화면은 한 페이지의 탭이다(`/?view=intercept` 등, 예전 주소도 그대로 열린다). 탭을 오가도 화면마다 보던 상태가 이어지고, 숨은 화면은 멈춰 있으며, 레이더 비교와 단일 레이더 화면은 같은 시뮬레이션을 본다. 화면마다 아래로 스크롤하면 설명 카드가 있다(등속 EKF와 IMM, 스코프·그래프·숫자 읽는 법).
- 2D 화면은 정적 웹앱으로도 배포한다. `.github/workflows/release.yml`이 `radar-web`을 WebAssembly로 빌드하고, 헤드리스 Chrome으로 네 화면을 확인한 뒤(`radar-web/smoke.py`) `kalman-radar-<태그>.tar.gz`를 릴리스에 올린다. Actions 화면에서 `tag`를 넣어 수동 실행하거나 `v*` 태그를 푸시하면 된다.
- `/classic` : 기계식 레이더 하나의 2D PPI와 3D 뷰.
- 옵션: `--port 9000`, `--seed 7`.

레이더 2종 × 필터 2종, 네 조합이 같은 표적을 동시에 추적한다. 두 레이더는 측정 정밀도가 같고 빔을 보내는 방식만 다르다. AESA는 360°를 본다고 가정한 단순화 모델이다.

예제의 잡음은 시드가 고정되어 있어 실행할 때마다 같은 결과가 나온다. SVG는 브라우저로 열면 된다.

### 사용 예

```rust
use kalman_rs::Kalman1D;

let mut kf = Kalman1D::new(0.0, 1.0, 1e-5, 0.16); // x0, P0, Q, R
for z in [5.1, 4.8, 5.3] {
    kf.predict();
    kf.update(z);
}
println!("{:.3} ± {:.3}", kf.x, kf.p.sqrt());
```

### 3D 모형과 라이선스

`radar-app/assets/models/`의 기체 모형 세 개는 bohmerang (https://sketchfab.com/bohmerang)의 작품이고 CC BY-NC-SA 4.0 라이선스다:
"F-16 Fighting Falcon - Fighter Jet - Free", "F-35 Lightning II - Fighter Jet - Free", "Sukhoi Su-35 - Fighter Jet - Free".
텍스처를 4096에서 2048 픽셀로 줄였다. 출처를 표기해야 하고, 상업적으로 쓸 수 없으며, 고친 것은 같은 라이선스로 배포해야 한다.
각 폴더의 `license.txt`에 원문이 있다. `radar-app/assets/vendor/three/`는 three.js (MIT 라이선스)다.
