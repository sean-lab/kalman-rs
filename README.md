# kalman-rs

칼만 필터를 이해하기 위한 Rust 학습용 크레이트.

## 구조

| 경로 | 내용 |
|---|---|
| `src/kalman1d.rs` | 1차원(스칼라) 칼만 필터 `Kalman1D` |
| `src/kalman.rs` | 행렬 칼만 필터 `KalmanFilter<N, M>` (const 제네릭, nalgebra) |
| `src/ekf.rs` | 확장 칼만 필터 `ExtendedKalmanFilter<N, M>` (야코비안 선형화) |
| `src/imm.rs` | IMM 필터 `Imm<N, M, K>`: 운동 모델 여러 개를 함께 돌려 기동 표적 추적 |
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
| `plots/` | 예제가 만드는 SVG 그래프 |

## 실행

```sh
cargo test --workspace          # 단위 테스트 43개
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

### 레이더 앱

```sh
cargo run -p radar_app --release                   # 브라우저에서 http://127.0.0.1:8080
cargo run -p radar_app --release -- --report 900   # 화면 없이 900초 돌리고 레이더 2종 × 필터 2종 오차 출력
cargo run -p radar_app --release -- --report-intercept 300   # 접근 표적 장면 300회의 탐지·확정 거리 출력
cargo run -p radar_app --release -- --report-multi 300       # 다중 표적 장면 300회: 기계식 TWS, 기계식 STT, AESA 비교
```

- `/` : 기계식 레이더와 AESA 레이더 비교 화면. 위쪽 "필터" 버튼으로 등속 EKF와 IMM(직선 + 좌선회 + 우선회)을 바꿔 볼 수 있다. 스코프 두 개, 선택한 표적의 처리 과정(예측 → 측정 → 연관 → 보정), 불확실성과 오차의 60초 기록.
- `/intercept` : 접근 표적 탐지 애니메이션. 다가오는 Su-35을 구형 F-16의 기계식 레이더와 F-35의 AESA 레이더가 각각 탐지·추적한다. 배속 조절과 다시 시작 버튼이 있고, 회차가 끝나면 자동으로 다음 회가 시작된다. 성능 수치는 설명용 가정값이다.
- `/multi` : 다중 표적 장면. 표적 네 대를 레이더 세 대가 본다. 기계식 레이더가 구역을 계속 스캔하며 추적하는 방식(TWS), 첫 트랙에 안테나를 고정하는 방식(STT), 탐색과 추적 빔을 번갈아 보내는 AESA를 나란히 비교한다. 요격이나 교전은 다루지 않고 탐지와 추적만 다룬다.
- `/cinematic2` : 다중 표적 장면 한 회(시드 2031)를 재생하는 38초짜리 2부. `--timeline2-seed`로 회차를 바꾼다.
- 두 시네마틱 화면은 주소에 `?lang=en`을 붙이면 자막과 화면 글자가 영어로 나온다.
- `/cinematic` : 접근 표적 장면 한 회(시드 2039)의 시뮬레이션 기록을 3D 카메라 연출로 재생하는 46초짜리 화면. 마우스를 올리면 재생 막대가 나온다. `--timeline-seed 7`로 다른 회차를 재생할 수 있다. `radar-app/assets/models/`에 3D 모형(glTF)이 있으면 그것으로 그리고, 없으면 단순한 모형으로 그린다.
- `/classic` : 기계식 레이더 하나의 2D PPI와 3D 뷰.
- 옵션: `--port 9000`, `--seed 7`.

레이더 2종 × 필터 2종, 네 조합이 같은 표적을 동시에 추적한다. 두 레이더는 측정 정밀도가 같고 빔을 보내는 방식만 다르다. AESA는 360°를 본다고 가정한 단순화 모델이다.

예제의 잡음은 시드가 고정되어 있어 실행할 때마다 같은 결과가 나온다.
SVG는 브라우저로 열면 된다.

## 사용 예

```rust
use kalman_rs::Kalman1D;

let mut kf = Kalman1D::new(0.0, 1.0, 1e-5, 0.16); // x0, P0, Q, R
for z in [5.1, 4.8, 5.3] {
    kf.predict();
    kf.update(z);
}
println!("{:.3} ± {:.3}", kf.x, kf.p.sqrt());
```

## 3D 모형과 라이선스

`radar-app/assets/models/`의 기체 모형 세 개는 bohmerang (https://sketchfab.com/bohmerang)의 작품이고 CC BY-NC-SA 4.0 라이선스다:
"F-16 Fighting Falcon - Fighter Jet - Free", "F-35 Lightning II - Fighter Jet - Free", "Sukhoi Su-35 - Fighter Jet - Free".
텍스처를 4096에서 2048 픽셀로 줄였다. 출처를 표기해야 하고, 상업적으로 쓸 수 없으며, 고친 것은 같은 라이선스로 배포해야 한다.
각 폴더의 `license.txt`에 원문이 있다. `radar-app/assets/vendor/three/`는 three.js (MIT 라이선스)다.
