//! 예제 2: 위치만 측정하는 센서로 2차원 물체를 추적한다 (행렬 칼만 필터, 등속 모델).
//!
//! 상태는 [x, y, vx, vy] 4차원이고 측정은 [x, y] 2차원이다.
//! 속도는 한 번도 측정하지 않지만, 필터가 위치 변화로부터 추정한다.
//!
//! 실행: `cargo run --example tracking`

mod common;

use common::*;
use kalman_rs::KalmanFilter;
use nalgebra::{Matrix2, Matrix2x4, Matrix4, Vector2, Vector4};
use plotters::prelude::*;

/// 속도 그래프의 세로축 범위 [m/s]
const V_RANGE: std::ops::Range<f64> = -2.0..7.0;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // ── 1. 시뮬레이션 설정 ──────────────────────────────────────────
    let dt: f64 = 0.2; // 측정 주기 [s]
    let steps = 200;
    let accel_sigma: f64 = 0.3; // 물체가 받는 무작위 가속도 [m/s²]
    let sensor_sigma: f64 = 2.0; // 위치 센서 잡음 [m]

    // 등속 모델: 위치 += 속도·dt, 속도는 유지
    #[rustfmt::skip]
    let f = Matrix4::new(
        1.0, 0.0, dt,  0.0,
        0.0, 1.0, 0.0, dt,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    );
    // 센서는 위치만 본다
    #[rustfmt::skip]
    let h = Matrix2x4::new(
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
    );
    // 무작위 가속도 a가 한 스텝 동안 주는 영향: 위치에 a·dt²/2, 속도에 a·dt.
    // 그 공분산이 Q다 (이산 백색잡음 가속도 모델).
    let (q_pp, q_pv, q_vv) = (dt.powi(4) / 4.0, dt.powi(3) / 2.0, dt.powi(2));
    #[rustfmt::skip]
    let q = Matrix4::new(
        q_pp, 0.0,  q_pv, 0.0,
        0.0,  q_pp, 0.0,  q_pv,
        q_pv, 0.0,  q_vv, 0.0,
        0.0,  q_pv, 0.0,  q_vv,
    ) * accel_sigma.powi(2);
    let r = Matrix2::identity() * sensor_sigma.powi(2);

    // ── 2. 참 궤적과 측정값 생성 ────────────────────────────────────
    let mut noise = Gaussian::new(42);
    let mut state = Vector4::new(0.0, 0.0, 3.0, 2.0); // 시작 위치 (0,0), 속도 (3,2) m/s
    let mut truth = Vec::with_capacity(steps);
    let mut measurements = Vec::with_capacity(steps);
    for _ in 0..steps {
        let (ax, ay) = (noise.sample(accel_sigma), noise.sample(accel_sigma));
        state = f * state + Vector4::new(ax * dt * dt / 2.0, ay * dt * dt / 2.0, ax * dt, ay * dt);
        truth.push(state);
        measurements.push(Vector2::new(
            state[0] + noise.sample(sensor_sigma),
            state[1] + noise.sample(sensor_sigma),
        ));
    }

    // ── 3. 필터 실행 ────────────────────────────────────────────────
    // 아무것도 모르는 상태에서 시작: 추정은 0, P는 크게
    // (위치는 ±수십 m, 속도는 ±5 m/s 정도 틀릴 수 있다고 본다).
    let p0 = Matrix4::from_diagonal(&Vector4::new(500.0, 500.0, 25.0, 25.0));
    let mut kf = KalmanFilter::<4, 2>::new(Vector4::zeros(), p0, f, h, q, r);
    let mut estimates = Vec::with_capacity(steps);
    for z in &measurements {
        kf.step(z)?;
        estimates.push(kf.x);
    }

    // ── 4. 수치 결과 ────────────────────────────────────────────────
    let pos_err = |a: &[f64], b: &[f64]| rmse(a, b);
    let col = |v: &[Vector4<f64>], i: usize| v.iter().map(|s| s[i]).collect::<Vec<_>>();
    let mcol = |i: usize| measurements.iter().map(|s| s[i]).collect::<Vec<_>>();
    let meas_rmse = (pos_err(&mcol(0), &col(&truth, 0)).powi(2)
        + pos_err(&mcol(1), &col(&truth, 1)).powi(2))
    .sqrt();
    let est_rmse = (pos_err(&col(&estimates, 0), &col(&truth, 0)).powi(2)
        + pos_err(&col(&estimates, 1), &col(&truth, 1)).powi(2))
    .sqrt();
    // 속도는 수렴 구간(앞 20스텝 제외)에서 평가
    let skip = 25;
    let vel_rmse = (pos_err(&col(&estimates, 2)[skip..], &col(&truth, 2)[skip..]).powi(2)
        + pos_err(&col(&estimates, 3)[skip..], &col(&truth, 3)[skip..]).powi(2))
    .sqrt();
    println!("위치 RMSE (측정값)        : {meas_rmse:.3} m");
    println!("위치 RMSE (칼만 추정)     : {est_rmse:.3} m");
    println!("속도 RMSE (칼만, {skip}스텝 이후): {vel_rmse:.3} m/s");

    // ── 5. 그래프 ───────────────────────────────────────────────────
    let path = plot_path("02_tracking.svg");
    let root = SVGBackend::new(&path, (1200, 560)).into_drawing_area();
    root.fill(&WHITE)?;
    let (left, right) = root.split_horizontally(640);

    // 왼쪽: 평면 위 궤적
    let xy = |v: &[Vector4<f64>]| v.iter().map(|s| (s[0], s[1])).collect::<Vec<_>>();
    let bounds = |i: usize| {
        let v = measurements.iter().map(|z| z[i]);
        (
            v.clone().fold(f64::INFINITY, f64::min),
            v.fold(f64::NEG_INFINITY, f64::max),
        )
    };
    let ((x_min, x_max), (y_min, y_max)) = (bounds(0), bounds(1));
    let mut chart = ChartBuilder::on(&left)
        .caption("2차원 추적: 궤적", (FONT, 20))
        .margin(12)
        .x_label_area_size(36)
        .y_label_area_size(52)
        .build_cartesian_2d(x_min - 5.0..x_max + 5.0, y_min - 5.0..y_max + 5.0)?;
    chart
        .configure_mesh()
        .light_line_style(TRANSPARENT)
        .x_label_formatter(&|v| format!("{v:.0}"))
        .y_label_formatter(&|v| format!("{v:.0}"))
        .x_desc("x [m]")
        .y_desc("y [m]")
        .draw()?;
    chart
        .draw_series(
            measurements
                .iter()
                .map(|z| Circle::new((z[0], z[1]), 3, MEAS.filled())),
        )?
        .label("측정값 (위치)")
        .legend(|(x, y)| Circle::new((x + 10, y), 3, MEAS.filled()));
    chart
        .draw_series(LineSeries::new(xy(&truth), TRUTH.stroke_width(2)))?
        .label("참 궤적")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], TRUTH.stroke_width(2)));
    chart
        .draw_series(LineSeries::new(xy(&estimates), EST.stroke_width(3)))?
        .label("칼만 추정")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], EST.stroke_width(3)));
    chart
        .configure_series_labels()
        .position(SeriesLabelPosition::UpperLeft)
        .background_style(WHITE.mix(0.9))
        .border_style(BLACK.mix(0.3))
        .label_font((FONT, 14))
        .draw()?;

    // 오른쪽: 한 번도 측정하지 않은 속도
    let ts = || (0..steps).map(|i| (i + 1) as f64 * dt);
    let mut chart = ChartBuilder::on(&right)
        .caption("측정하지 않은 속도의 추정", (FONT, 20))
        .margin(12)
        .x_label_area_size(36)
        .y_label_area_size(52)
        .build_cartesian_2d(0.0..steps as f64 * dt, V_RANGE)?;
    chart
        .configure_mesh()
        .light_line_style(TRANSPARENT)
        .x_label_formatter(&|v| format!("{v:.0}"))
        .x_desc("시간 [s]")
        .y_desc("속도 [m/s]")
        .draw()?;
    for (i, name, color) in [(2, "vx", EST), (3, "vy", ACCENT)] {
        chart
            .draw_series(LineSeries::new(
                ts().zip(col(&truth, i)),
                color.mix(0.45).stroke_width(2),
            ))?
            .label(format!("{name} 참값"))
            .legend(move |(x, y)| {
                PathElement::new(vec![(x, y), (x + 20, y)], color.mix(0.45).stroke_width(2))
            });
        chart
            .draw_series(LineSeries::new(
                ts().zip(col(&estimates, i)),
                color.stroke_width(3),
            ))?
            .label(format!("{name} 추정"))
            .legend(move |(x, y)| {
                PathElement::new(vec![(x, y), (x + 20, y)], color.stroke_width(3))
            });
    }
    chart
        .configure_series_labels()
        .position(SeriesLabelPosition::UpperRight)
        .background_style(WHITE.mix(0.9))
        .border_style(BLACK.mix(0.3))
        .label_font((FONT, 14))
        .draw()?;

    root.present()?;
    println!("그래프 저장               : {}", path.display());
    Ok(())
}
