//! 예제 7: 같은 레이더 추적 문제를 EKF와 UKF로 풀어 비교한다.
//!
//! 거리는 정확하지만(1 m) 방위각이 부정확한(6°) 레이더를 쓴다. 이때 표적이 있을 법한 영역은
//! 원호를 따라 휜 "바나나" 모양이 되어, 한 점에서 직선으로 근사하는 EKF에 불리하다.
//! 측정 잡음을 바꿔 가며 300번씩 돌려 평균 오차를 비교한다.
//!
//! 실행: `cargo run --release --example ukf_vs_ekf`

mod common;

use common::*;
use kalman_rs::ekf::wrap_angle;
use kalman_rs::{ExtendedKalmanFilter, UnscentedKalmanFilter};
use nalgebra::{Matrix2, Matrix2x4, Matrix4, Vector2, Vector4};
use plotters::prelude::*;

const DT: f64 = 1.0;
const STEPS: usize = 60;
const RUNS: usize = 300;

fn h(s: &Vector4<f64>) -> Vector2<f64> {
    Vector2::new(s[0].hypot(s[1]), s[1].atan2(s[0]))
}
fn h_jacobian(s: &Vector4<f64>) -> Matrix2x4<f64> {
    let (x, y) = (s[0], s[1]);
    let d2 = (x * x + y * y).max(1e-9);
    let d = d2.sqrt();
    Matrix2x4::new(x / d, y / d, 0.0, 0.0, -y / d2, x / d2, 0.0, 0.0)
}
fn residual(z: &Vector2<f64>, zp: &Vector2<f64>) -> Vector2<f64> {
    Vector2::new(z[0] - zp[0], wrap_angle(z[1] - zp[1]))
}

/// 한 조건(거리 잡음, 방위각 잡음)에서 RUNS번 돌려 스텝별 위치 RMSE를 돌려준다: (EKF, UKF)
fn monte_carlo(range_sigma: f64, bearing_sigma: f64, seed: u64) -> (Vec<f64>, Vec<f64>) {
    #[rustfmt::skip]
    let f = Matrix4::new(
        1.0, 0.0, DT,  0.0,
        0.0, 1.0, 0.0, DT,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    );
    let q = Matrix4::from_diagonal(&Vector4::new(0.25, 0.25, 1.0, 1.0)) * 0.05f64.powi(2);
    let r = Matrix2::new(range_sigma.powi(2), 0.0, 0.0, bearing_sigma.powi(2));
    let (mut ekf_sq, mut ukf_sq) = (vec![0.0; STEPS], vec![0.0; STEPS]);
    let mut noise = Gaussian::new(seed);

    for _ in 0..RUNS {
        // 표적은 레이더 북쪽 60 m를 서쪽에서 동쪽으로 지나간다
        let mut truth = Vector4::new(-240.0, 60.0, 8.0, 0.0);
        // 초기 추정: 참 위치에서 수십 m 벗어난 곳, 속도는 모름
        let x0 = Vector4::new(
            truth[0] + noise.sample(30.0),
            truth[1] + noise.sample(30.0),
            0.0,
            0.0,
        );
        let p0 = Matrix4::from_diagonal(&Vector4::new(900.0, 900.0, 100.0, 100.0));
        let mut ekf = ExtendedKalmanFilter::<4, 2>::new(x0, p0, q, r);
        let mut ukf = UnscentedKalmanFilter::<4, 2>::new(x0, p0, q, r);

        for k in 0..STEPS {
            truth = f * truth;
            let ideal = h(&truth);
            let z = Vector2::new(
                ideal[0] + noise.sample(range_sigma),
                wrap_angle(ideal[1] + noise.sample(bearing_sigma)),
            );

            ekf.predict(|x| f * x, |_| f);
            let _ = ekf.update_with_residual(&z, h, h_jacobian, residual);
            let ukf_ok = ukf
                .predict(|x| f * x)
                .and_then(|_| ukf.update_with_residual(&z, h, residual));
            if ukf_ok.is_err() {
                // P가 양의 정부호를 잃으면 시그마 점을 만들 수 없다. 초기 공분산으로 되돌린다.
                ukf.p = p0;
            }
            ekf_sq[k] += (ekf.x - truth).fixed_rows::<2>(0).norm_squared();
            ukf_sq[k] += (ukf.x - truth).fixed_rows::<2>(0).norm_squared();
        }
    }
    let to_rmse = |sq: Vec<f64>| {
        sq.into_iter()
            .map(|s| (s / RUNS as f64).sqrt())
            .collect::<Vec<_>>()
    };
    (to_rmse(ekf_sq), to_rmse(ukf_sq))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let overall = |v: &[f64]| (v.iter().map(|e| e * e).sum::<f64>() / v.len() as f64).sqrt();
    // (이름, 거리 잡음 [m], 방위각 잡음 [도])
    let cases: [(&str, f64, f64); 3] = [
        ("거리 5 m, 방위각 1°", 5.0, 1.0),
        ("거리 1 m, 방위각 6°", 1.0, 6.0),
        ("거리 0.3 m, 방위각 12°", 0.3, 12.0),
    ];
    let mut results = Vec::new();
    println!(
        "{:<26}{:>12}{:>12}{:>10}",
        "측정 잡음", "EKF RMSE", "UKF RMSE", "차이"
    );
    for (i, (name, range_sigma, bearing_deg)) in cases.iter().enumerate() {
        let (ekf, ukf) = monte_carlo(*range_sigma, bearing_deg.to_radians(), 100 + i as u64);
        let (e, u) = (overall(&ekf), overall(&ukf));
        println!(
            "{name:<22}{e:>10.2} m{u:>10.2} m{:>9.1}%",
            100.0 * (u - e) / e
        );
        results.push((name, ekf, ukf));
    }

    let path = plot_path("07_ukf_vs_ekf.svg");
    let root = SVGBackend::new(&path, (1200, 420)).into_drawing_area();
    root.fill(&WHITE)?;
    let panels = root.split_evenly((1, 3));
    for ((name, ekf, ukf), panel) in results.iter().zip(&panels) {
        let top = ekf.iter().chain(ukf.iter()).copied().fold(0.0, f64::max) * 1.1;
        let mut chart = ChartBuilder::on(panel)
            .caption(*name, (FONT, 17))
            .margin(12)
            .x_label_area_size(34)
            .y_label_area_size(48)
            .build_cartesian_2d(0.0..STEPS as f64, 0.0..top)?;
        chart
            .configure_mesh()
            .light_line_style(TRANSPARENT)
            .x_label_formatter(&|v| format!("{v:.0}"))
            .y_label_formatter(&|v| format!("{v:.0}"))
            .x_desc("스텝")
            .y_desc("위치 RMSE [m] (300회 평균)")
            .draw()?;
        let xs = || (0..STEPS).map(|k| (k + 1) as f64);
        chart
            .draw_series(LineSeries::new(
                xs().zip(ekf.iter().copied()),
                ACCENT.stroke_width(3),
            ))?
            .label("EKF")
            .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], ACCENT.stroke_width(3)));
        chart
            .draw_series(LineSeries::new(
                xs().zip(ukf.iter().copied()),
                EST.stroke_width(3),
            ))?
            .label("UKF")
            .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], EST.stroke_width(3)));
        chart
            .configure_series_labels()
            .position(SeriesLabelPosition::UpperRight)
            .background_style(WHITE.mix(0.9))
            .border_style(BLACK.mix(0.3))
            .label_font((FONT, 14))
            .draw()?;
    }
    root.present()?;
    println!("그래프 저장: {}", path.display());
    Ok(())
}
