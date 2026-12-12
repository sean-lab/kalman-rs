//! 예제 4: 레이더로 물체를 추적한다 (확장 칼만 필터).
//!
//! 레이더는 원점에 있고 물체까지의 거리와 방위각만 측정한다.
//! 상태 [x, y, vx, vy]에서 측정 [거리, 방위각]으로 가는 함수가 비선형이라 EKF가 필요하다.
//!
//! 실행: `cargo run --example radar`

mod common;

use common::*;
use kalman_rs::ExtendedKalmanFilter;
use kalman_rs::ekf::{numerical_jacobian, wrap_angle};
use nalgebra::{Matrix2, Matrix2x4, Matrix4, Vector2, Vector4};
use plotters::prelude::*;

/// 측정 함수 h(x): 상태 → [거리, 방위각]
fn h(s: &Vector4<f64>) -> Vector2<f64> {
    Vector2::new(s[0].hypot(s[1]), s[1].atan2(s[0]))
}

/// h의 야코비안 ∂h/∂x (2×4). 속도는 측정에 영향을 주지 않으므로 뒤 두 열은 0이다.
fn h_jacobian(s: &Vector4<f64>) -> Matrix2x4<f64> {
    let (x, y) = (s[0], s[1]);
    let d2 = x * x + y * y;
    let d = d2.sqrt();
    #[rustfmt::skip]
    let jac = Matrix2x4::new(
         x / d,   y / d,  0.0, 0.0,
        -y / d2,  x / d2, 0.0, 0.0,
    );
    jac
}

/// 잔차: 거리는 그냥 빼고, 방위각은 (−π, π]로 접는다.
fn residual(z: &Vector2<f64>, z_pred: &Vector2<f64>) -> Vector2<f64> {
    Vector2::new(z[0] - z_pred[0], wrap_angle(z[1] - z_pred[1]))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // ── 1. 시뮬레이션 설정 ──────────────────────────────────────────
    let dt: f64 = 0.5; // 측정 주기 [s]
    let steps = 100;
    let accel_sigma: f64 = 0.1; // 무작위 가속도 [m/s²]
    let range_sigma: f64 = 2.0; // 거리 잡음 [m]
    let bearing_sigma: f64 = 2.0_f64.to_radians(); // 방위각 잡음 [rad] (2°)

    // 운동 모델은 예제 2와 같은 등속 모델이라 선형이다. 비선형인 것은 측정뿐이다.
    #[rustfmt::skip]
    let f_mat = Matrix4::new(
        1.0, 0.0, dt,  0.0,
        0.0, 1.0, 0.0, dt,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    );
    let (q_pp, q_pv, q_vv) = (dt.powi(4) / 4.0, dt.powi(3) / 2.0, dt.powi(2));
    #[rustfmt::skip]
    let q = Matrix4::new(
        q_pp, 0.0,  q_pv, 0.0,
        0.0,  q_pp, 0.0,  q_pv,
        q_pv, 0.0,  q_vv, 0.0,
        0.0,  q_pv, 0.0,  q_vv,
    ) * accel_sigma.powi(2);
    let r = Matrix2::new(range_sigma.powi(2), 0.0, 0.0, bearing_sigma.powi(2));

    // 손으로 유도한 야코비안을 수치 미분과 대조한다.
    let probe = Vector4::new(-80.0, 55.0, 6.0, 0.0);
    let jac_err = (h_jacobian(&probe) - numerical_jacobian(h, &probe, 1e-5))
        .abs()
        .max();
    assert!(jac_err < 1e-8, "야코비안이 수치 미분과 다릅니다: {jac_err}");
    println!("야코비안 검증 (해석 vs 수치) 최대 차이: {jac_err:.1e}");

    // ── 2. 참 궤적과 측정값 생성 ────────────────────────────────────
    // 물체는 레이더 북쪽 50 m 지점을 서쪽에서 동쪽으로 지나간다.
    let mut noise = Gaussian::new(11);
    let mut state = Vector4::new(-150.0, 50.0, 6.0, 0.0);
    let mut truth = Vec::with_capacity(steps);
    let mut measurements = Vec::with_capacity(steps);
    for _ in 0..steps {
        let (ax, ay) = (noise.sample(accel_sigma), noise.sample(accel_sigma));
        state =
            f_mat * state + Vector4::new(ax * dt * dt / 2.0, ay * dt * dt / 2.0, ax * dt, ay * dt);
        truth.push(state);
        let z = h(&state);
        measurements.push(Vector2::new(
            z[0] + noise.sample(range_sigma),
            wrap_angle(z[1] + noise.sample(bearing_sigma)),
        ));
    }
    // 비교용: 측정값을 그대로 직교좌표로 바꾼 위치
    let raw_xy: Vec<(f64, f64)> = measurements
        .iter()
        .map(|z| (z[0] * z[1].cos(), z[0] * z[1].sin()))
        .collect();

    // ── 3. 필터 실행 ────────────────────────────────────────────────
    // 첫 측정을 직교좌표로 바꿔 초기 위치로 쓴다. 속도는 모르므로 0, P는 크게.
    let x0 = Vector4::new(raw_xy[0].0, raw_xy[0].1, 0.0, 0.0);
    let p0 = Matrix4::from_diagonal(&Vector4::new(25.0, 25.0, 100.0, 100.0));
    let mut ekf = ExtendedKalmanFilter::<4, 2>::new(x0, p0, q, r);

    let mut estimates = Vec::with_capacity(steps);
    estimates.push(ekf.x);
    for z in &measurements[1..] {
        ekf.predict(|x| f_mat * x, |_| f_mat);
        ekf.update_with_residual(z, h, h_jacobian, residual)?;
        estimates.push(ekf.x);
    }

    // ── 4. 수치 결과 ────────────────────────────────────────────────
    let dist = |a: (f64, f64), b: &Vector4<f64>| (a.0 - b[0]).hypot(a.1 - b[1]);
    let raw_err: Vec<f64> = raw_xy
        .iter()
        .zip(&truth)
        .map(|(&m, t)| dist(m, t))
        .collect();
    let est_err: Vec<f64> = estimates
        .iter()
        .zip(&truth)
        .map(|(e, t)| dist((e[0], e[1]), t))
        .collect();
    let zeros = vec![0.0; steps];
    println!(
        "위치 RMSE (측정값 좌표 변환): {:.3} m",
        rmse(&raw_err, &zeros)
    );
    println!(
        "위치 RMSE (EKF 추정)        : {:.3} m",
        rmse(&est_err, &zeros)
    );
    let last = estimates[steps - 1];
    let last_true = truth[steps - 1];
    println!(
        "마지막 속도 추정            : ({:.2}, {:.2}) m/s, 참값 ({:.2}, {:.2}) m/s",
        last[2], last[3], last_true[2], last_true[3]
    );

    // ── 5. 그래프 ───────────────────────────────────────────────────
    let path = plot_path("04_radar.svg");
    let root = SVGBackend::new(&path, (1200, 560)).into_drawing_area();
    root.fill(&WHITE)?;
    let (left, right) = root.split_horizontally(680);

    let mut chart = ChartBuilder::on(&left)
        .caption("레이더 추적: 궤적", (FONT, 20))
        .margin(12)
        .x_label_area_size(36)
        .y_label_area_size(52)
        .build_cartesian_2d(-175.0..175.0, -15.0..95.0)?;
    chart
        .configure_mesh()
        .light_line_style(TRANSPARENT)
        .x_label_formatter(&|v| format!("{v:.0}"))
        .y_label_formatter(&|v| format!("{v:.0}"))
        .x_desc("x [m]")
        .y_desc("y [m]")
        .draw()?;
    chart
        .draw_series(raw_xy.iter().map(|&p| Circle::new(p, 3, MEAS.filled())))?
        .label("측정값 (좌표 변환)")
        .legend(|(x, y)| Circle::new((x + 10, y), 3, MEAS.filled()));
    chart
        .draw_series(LineSeries::new(
            truth.iter().map(|s| (s[0], s[1])),
            TRUTH.stroke_width(2),
        ))?
        .label("참 궤적")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], TRUTH.stroke_width(2)));
    chart
        .draw_series(LineSeries::new(
            estimates.iter().map(|s| (s[0], s[1])),
            EST.stroke_width(3),
        ))?
        .label("EKF 추정")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], EST.stroke_width(3)));
    chart
        .draw_series(std::iter::once(TriangleMarker::new(
            (0.0, 0.0),
            9,
            ACCENT.filled(),
        )))?
        .label("레이더")
        .legend(|(x, y)| TriangleMarker::new((x + 10, y), 6, ACCENT.filled()));
    chart
        .configure_series_labels()
        .position(SeriesLabelPosition::UpperRight)
        .background_style(WHITE.mix(0.9))
        .border_style(BLACK.mix(0.3))
        .label_font((FONT, 14))
        .draw()?;

    let ts = || (0..steps).map(|i| (i + 1) as f64 * dt);
    let mut chart = ChartBuilder::on(&right)
        .caption("위치 오차", (FONT, 20))
        .margin(12)
        .x_label_area_size(36)
        .y_label_area_size(52)
        .build_cartesian_2d(0.0..steps as f64 * dt, 0.0..16.0)?;
    chart
        .configure_mesh()
        .light_line_style(TRANSPARENT)
        .x_label_formatter(&|v| format!("{v:.0}"))
        .y_label_formatter(&|v| format!("{v:.0}"))
        .x_desc("시간 [s]")
        .y_desc("참 위치와의 거리 [m]")
        .draw()?;
    chart
        .draw_series(LineSeries::new(
            ts().zip(raw_err.iter().copied()),
            MEAS.stroke_width(2),
        ))?
        .label("측정값")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], MEAS.stroke_width(2)));
    chart
        .draw_series(LineSeries::new(
            ts().zip(est_err.iter().copied()),
            EST.stroke_width(3),
        ))?
        .label("EKF 추정")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], EST.stroke_width(3)));
    chart
        .configure_series_labels()
        .position(SeriesLabelPosition::UpperRight)
        .background_style(WHITE.mix(0.9))
        .border_style(BLACK.mix(0.3))
        .label_font((FONT, 14))
        .draw()?;

    root.present()?;
    println!("그래프 저장                 : {}", path.display());
    Ok(())
}
