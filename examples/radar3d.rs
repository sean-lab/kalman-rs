//! 예제 5: 3차원 레이더로 항공기를 추적한다 (확장 칼만 필터, 고도 포함).
//!
//! 상태는 [x, y, z, vx, vy, vz] 6차원, 측정은 [거리, 방위각, 고각] 3차원이다.
//! x는 동쪽, y는 북쪽, z는 고도다.
//!
//! 실행: `cargo run --example radar3d`

mod common;

use common::*;
use kalman_rs::ExtendedKalmanFilter;
use kalman_rs::ekf::{numerical_jacobian, wrap_angle};
use nalgebra::{Matrix3, Matrix3x6, Matrix6, Vector3, Vector6};
use plotters::prelude::*;

/// 측정 함수 h(x): 상태 → [거리, 방위각, 고각]
fn h(s: &Vector6<f64>) -> Vector3<f64> {
    let (x, y, z) = (s[0], s[1], s[2]);
    let ground = x.hypot(y); // 수평 거리
    Vector3::new(ground.hypot(z), y.atan2(x), z.atan2(ground))
}

/// h의 야코비안 ∂h/∂x (3×6). 속도 열은 모두 0이다.
fn h_jacobian(s: &Vector6<f64>) -> Matrix3x6<f64> {
    let (x, y, z) = (s[0], s[1], s[2]);
    let g2 = x * x + y * y; // 수평 거리²
    let g = g2.sqrt();
    let r2 = g2 + z * z; // 거리²
    let r = r2.sqrt();
    #[rustfmt::skip]
    let jac = Matrix3x6::new(
         x / r,             y / r,            z / r,  0.0, 0.0, 0.0,
        -y / g2,            x / g2,           0.0,    0.0, 0.0, 0.0,
        -x * z / (r2 * g), -y * z / (r2 * g), g / r2, 0.0, 0.0, 0.0,
    );
    jac
}

/// 잔차: 거리는 그냥 빼고, 두 각도는 (−π, π]로 접는다.
fn residual(z: &Vector3<f64>, z_pred: &Vector3<f64>) -> Vector3<f64> {
    Vector3::new(
        z[0] - z_pred[0],
        wrap_angle(z[1] - z_pred[1]),
        wrap_angle(z[2] - z_pred[2]),
    )
}

/// 측정값 [거리, 방위각, 고각]을 직교좌표 (x, y, z)로 바꾼다.
fn to_cartesian(m: &Vector3<f64>) -> Vector3<f64> {
    let (r, az, el) = (m[0], m[1], m[2]);
    Vector3::new(
        r * el.cos() * az.cos(),
        r * el.cos() * az.sin(),
        r * el.sin(),
    )
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // ── 1. 시뮬레이션 설정 ──────────────────────────────────────────
    let dt: f64 = 0.5; // 측정 주기 [s]
    let steps = 120;
    let accel_sigma: f64 = 0.5; // 무작위 가속도 [m/s²]
    let range_sigma: f64 = 5.0; // 거리 잡음 [m]
    let angle_sigma: f64 = 0.5_f64.to_radians(); // 방위각·고각 잡음 [rad] (0.5°)

    // 등속 모델을 3축으로 확장: 위치 += 속도·dt
    let mut f_mat = Matrix6::<f64>::identity();
    let mut q = Matrix6::<f64>::zeros();
    for i in 0..3 {
        f_mat[(i, i + 3)] = dt;
        q[(i, i)] = dt.powi(4) / 4.0;
        q[(i, i + 3)] = dt.powi(3) / 2.0;
        q[(i + 3, i)] = dt.powi(3) / 2.0;
        q[(i + 3, i + 3)] = dt.powi(2);
    }
    q *= accel_sigma.powi(2);
    let r = Matrix3::from_diagonal(&Vector3::new(
        range_sigma.powi(2),
        angle_sigma.powi(2),
        angle_sigma.powi(2),
    ));

    // 손으로 유도한 야코비안을 수치 미분과 대조한다.
    let probe = Vector6::new(-900.0, 700.0, 350.0, 50.0, 0.0, 5.0);
    let jac_err = (h_jacobian(&probe) - numerical_jacobian(h, &probe, 1e-4))
        .abs()
        .max();
    assert!(jac_err < 1e-8, "야코비안이 수치 미분과 다릅니다: {jac_err}");
    println!("야코비안 검증 (해석 vs 수치) 최대 차이: {jac_err:.1e}");

    // ── 2. 참 궤적과 측정값 생성 ────────────────────────────────────
    // 항공기는 레이더 북쪽 800 m를 동쪽으로 50 m/s로 지나가며 초당 5 m씩 상승한다.
    let mut noise = Gaussian::new(5);
    let mut state = Vector6::new(-1500.0, 800.0, 200.0, 50.0, 0.0, 5.0);
    let mut truth = Vec::with_capacity(steps);
    let mut measurements = Vec::with_capacity(steps);
    for _ in 0..steps {
        let a = Vector3::new(
            noise.sample(accel_sigma),
            noise.sample(accel_sigma),
            noise.sample(accel_sigma),
        );
        let mut kick = Vector6::zeros();
        for i in 0..3 {
            kick[i] = a[i] * dt * dt / 2.0;
            kick[i + 3] = a[i] * dt;
        }
        state = f_mat * state + kick;
        truth.push(state);
        let z = h(&state);
        measurements.push(Vector3::new(
            z[0] + noise.sample(range_sigma),
            wrap_angle(z[1] + noise.sample(angle_sigma)),
            wrap_angle(z[2] + noise.sample(angle_sigma)),
        ));
    }
    let raw: Vec<Vector3<f64>> = measurements.iter().map(to_cartesian).collect();

    // ── 3. 필터 실행 ────────────────────────────────────────────────
    // 첫 측정을 직교좌표로 바꿔 초기 위치로 쓴다. 속도는 모르므로 0, P는 크게.
    let x0 = Vector6::new(raw[0][0], raw[0][1], raw[0][2], 0.0, 0.0, 0.0);
    let p0 = Matrix6::from_diagonal(&Vector6::new(400.0, 400.0, 400.0, 2500.0, 2500.0, 2500.0));
    let mut ekf = ExtendedKalmanFilter::<6, 3>::new(x0, p0, q, r);

    let mut estimates = Vec::with_capacity(steps);
    estimates.push(ekf.x);
    for z in &measurements[1..] {
        ekf.predict(|x| f_mat * x, |_| f_mat);
        ekf.update_with_residual(z, h, h_jacobian, residual)?;
        estimates.push(ekf.x);
    }

    // ── 4. 수치 결과 ────────────────────────────────────────────────
    let pos = |s: &Vector6<f64>| Vector3::new(s[0], s[1], s[2]);
    let zeros = vec![0.0; steps];
    let raw_err: Vec<f64> = raw
        .iter()
        .zip(&truth)
        .map(|(m, t)| (m - pos(t)).norm())
        .collect();
    let est_err: Vec<f64> = estimates
        .iter()
        .zip(&truth)
        .map(|(e, t)| (pos(e) - pos(t)).norm())
        .collect();
    let alt = |v: &[Vector6<f64>]| v.iter().map(|s| s[2]).collect::<Vec<_>>();
    let raw_alt: Vec<f64> = raw.iter().map(|m| m[2]).collect();
    println!(
        "3D 위치 RMSE (측정값 좌표 변환): {:.2} m",
        rmse(&raw_err, &zeros)
    );
    println!(
        "3D 위치 RMSE (EKF 추정)        : {:.2} m",
        rmse(&est_err, &zeros)
    );
    println!(
        "고도 RMSE (측정값 좌표 변환)   : {:.2} m",
        rmse(&raw_alt, &alt(&truth))
    );
    println!(
        "고도 RMSE (EKF 추정)           : {:.2} m",
        rmse(&alt(&estimates), &alt(&truth))
    );
    let (last, last_true) = (estimates[steps - 1], truth[steps - 1]);
    println!(
        "마지막 속도 추정               : ({:.1}, {:.1}, {:.1}) m/s, 참값 ({:.1}, {:.1}, {:.1}) m/s",
        last[3], last[4], last[5], last_true[3], last_true[4], last_true[5]
    );

    // ── 5. 그래프 ───────────────────────────────────────────────────
    let path = plot_path("05_radar3d.svg");
    let root = SVGBackend::new(&path, (1280, 680)).into_drawing_area();
    root.fill(&WHITE)?;
    let (left, right) = root.split_horizontally(760);
    let (right_top, right_bottom) = right.split_vertically(340);

    // 왼쪽: 3D 궤적. plotters의 3D 좌표는 (가로, 세로, 깊이)이므로 (동쪽 x, 고도 z, 북쪽 y) 순서로 넣는다.
    let p3 = |x: f64, y: f64, z: f64| (x, z, y);
    let mut chart = ChartBuilder::on(&left)
        .caption(
            "3차원 레이더 추적 (가로: 동쪽 x, 세로: 고도 z, 깊이: 북쪽 y) [m]",
            (FONT, 18),
        )
        .margin(16)
        .build_cartesian_3d(-1600.0..1600.0, 0.0..600.0, 0.0..1200.0)?;
    chart.with_projection(|mut pb| {
        pb.yaw = 0.5;
        pb.pitch = 0.22;
        pb.scale = 0.78;
        pb.into_matrix()
    });
    chart
        .configure_axes()
        .light_grid_style(BLACK.mix(0.08))
        .max_light_lines(2)
        .label_style((FONT, 12))
        .x_labels(7)
        .y_labels(7)
        .z_labels(4)
        .x_formatter(&|v| format!("{v:.0}"))
        .y_formatter(&|v| format!("{v:.0}"))
        .z_formatter(&|v| format!("{v:.0}"))
        .draw()?;
    // 지면에 드리운 그림자: 깊이감을 주고, 고도가 변하는 것을 보여 준다.
    chart
        .draw_series(LineSeries::new(
            truth.iter().map(|s| p3(s[0], s[1], 0.0)),
            TRUTH.mix(0.3).stroke_width(2),
        ))?
        .label("참 궤적의 지면 그림자")
        .legend(|(x, y)| {
            PathElement::new(vec![(x, y), (x + 20, y)], TRUTH.mix(0.3).stroke_width(2))
        });
    for i in (0..steps).step_by(20).chain(std::iter::once(steps - 1)) {
        let s = truth[i];
        chart.draw_series(LineSeries::new(
            [p3(s[0], s[1], 0.0), p3(s[0], s[1], s[2])],
            TRUTH.mix(0.2),
        ))?;
    }
    chart
        .draw_series(
            raw.iter()
                .map(|m| Circle::new(p3(m[0], m[1], m[2]), 3, MEAS.filled())),
        )?
        .label("측정값 (좌표 변환)")
        .legend(|(x, y)| Circle::new((x + 10, y), 3, MEAS.filled()));
    chart
        .draw_series(LineSeries::new(
            truth.iter().map(|s| p3(s[0], s[1], s[2])),
            TRUTH.stroke_width(2),
        ))?
        .label("참 궤적")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], TRUTH.stroke_width(2)));
    chart
        .draw_series(LineSeries::new(
            estimates.iter().map(|s| p3(s[0], s[1], s[2])),
            EST.stroke_width(3),
        ))?
        .label("EKF 추정")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], EST.stroke_width(3)));
    chart
        .draw_series(std::iter::once(TriangleMarker::new(
            p3(0.0, 0.0, 0.0),
            10,
            ACCENT.filled(),
        )))?
        .label("레이더")
        .legend(|(x, y)| TriangleMarker::new((x + 10, y), 6, ACCENT.filled()));
    chart
        .configure_series_labels()
        .position(SeriesLabelPosition::UpperRight)
        .background_style(WHITE.mix(0.9))
        .border_style(BLACK.mix(0.3))
        .label_font((FONT, 13))
        .draw()?;

    // 오른쪽 위: 고도
    let ts = || (0..steps).map(|i| (i + 1) as f64 * dt);
    let mut chart = ChartBuilder::on(&right_top)
        .caption("고도", (FONT, 18))
        .margin(12)
        .x_label_area_size(34)
        .y_label_area_size(56)
        .build_cartesian_2d(0.0..steps as f64 * dt, 150.0..560.0)?;
    chart
        .configure_mesh()
        .light_line_style(TRANSPARENT)
        .x_label_formatter(&|v| format!("{v:.0}"))
        .y_label_formatter(&|v| format!("{v:.0}"))
        .x_desc("시간 [s]")
        .y_desc("고도 z [m]")
        .draw()?;
    chart
        .draw_series(
            ts().zip(&raw_alt)
                .map(|(t, &z)| Circle::new((t, z), 3, MEAS.filled())),
        )?
        .label("측정값")
        .legend(|(x, y)| Circle::new((x + 10, y), 3, MEAS.filled()));
    chart
        .draw_series(LineSeries::new(
            ts().zip(alt(&truth)),
            TRUTH.stroke_width(2),
        ))?
        .label("참값")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], TRUTH.stroke_width(2)));
    chart
        .draw_series(LineSeries::new(
            ts().zip(alt(&estimates)),
            EST.stroke_width(3),
        ))?
        .label("EKF 추정")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], EST.stroke_width(3)));
    chart
        .configure_series_labels()
        .position(SeriesLabelPosition::UpperLeft)
        .background_style(WHITE.mix(0.9))
        .border_style(BLACK.mix(0.3))
        .label_font((FONT, 13))
        .draw()?;

    // 오른쪽 아래: 3D 위치 오차
    let mut chart = ChartBuilder::on(&right_bottom)
        .caption("3D 위치 오차", (FONT, 18))
        .margin(12)
        .x_label_area_size(34)
        .y_label_area_size(56)
        .build_cartesian_2d(0.0..steps as f64 * dt, 0.0..50.0)?;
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
        .label_font((FONT, 13))
        .draw()?;

    root.present()?;
    println!("그래프 저장                    : {}", path.display());
    Ok(())
}
