//! 예제 6: 모델 개선. 예제 3의 온도 추정에 "변화율" 상태를 추가한다.
//!
//! 1상태 필터는 "온도는 변하지 않는다"고 가정하므로 변화를 뒤늦게 따라간다.
//! 2상태 필터 [온도, 변화율]는 "온도는 일정한 속도로 변한다"고 가정해 변화를 미리 반영한다.
//!
//! 실행: `cargo run --example rate_model`

mod common;

use common::*;
use kalman_rs::{Kalman1D, KalmanFilter};
use nalgebra::{Matrix1, Matrix1x2, Matrix2, Vector1, Vector2};
use plotters::prelude::*;
use std::f64::consts::TAU;

/// 추정값을 몇 스텝 앞당겨야 참값과 가장 잘 맞는가 (지연의 크기).
fn lag_steps(estimates: &[f64], truth: &[f64]) -> usize {
    (0..40)
        .min_by(|&a, &b| {
            let err = |shift: usize| rmse(&estimates[shift..], &truth[..truth.len() - shift]);
            err(a).total_cmp(&err(b))
        })
        .unwrap_or(0)
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // 예제 3과 같은 데이터: 20°C 중심, 주기 150스텝, 진폭 3°C, 온도계 잡음 1°C
    let steps = 300;
    let sensor_sigma = 1.0;
    let truth: Vec<f64> = (0..steps)
        .map(|k| 20.0 + 3.0 * (TAU * k as f64 / 150.0).sin())
        .collect();
    let mut noise = Gaussian::new(2024);
    let measurements: Vec<f64> = truth
        .iter()
        .map(|t| t + noise.sample(sensor_sigma))
        .collect();
    let r = sensor_sigma * sensor_sigma;

    // 1상태 필터 (예제 3에서 가장 좋았던 Q = 0.1)
    let mut one = Kalman1D::new(measurements[0], 1.0, 0.1, r);
    let one_est: Vec<f64> = measurements.iter().map(|&z| one.step(z)).collect();

    // 2상태 필터: x = [온도, 스텝당 변화율], 온도 += 변화율
    let run_two = |rate_noise: f64| -> Vec<f64> {
        // 변화율이 스텝마다 rate_noise(표준편차)만큼 흔들린다고 본다
        let q = Matrix2::new(0.25, 0.5, 0.5, 1.0) * rate_noise * rate_noise;
        let mut kf = KalmanFilter::<2, 1>::new(
            Vector2::new(measurements[0], 0.0),
            Matrix2::new(1.0, 0.0, 0.0, 0.1),
            Matrix2::new(1.0, 1.0, 0.0, 1.0),
            Matrix1x2::new(1.0, 0.0),
            q,
            Matrix1::new(r),
        );
        measurements
            .iter()
            .map(|&z| {
                kf.step(&Vector1::new(z)).expect("S는 항상 양수");
                kf.x[0]
            })
            .collect()
    };

    println!(
        "측정값 RMSE                 : {:.3} °C",
        rmse(&measurements, &truth)
    );
    println!(
        "1상태 (Q = 0.1)             : RMSE {:.3} °C, 지연 {}스텝",
        rmse(&one_est, &truth),
        lag_steps(&one_est, &truth)
    );
    let candidates = [0.003, 0.01, 0.02, 0.03, 0.05, 0.1];
    for sigma in candidates {
        let est = run_two(sigma);
        println!(
            "2상태 (변화율 잡음 {sigma:<5}) : RMSE {:.3} °C, 지연 {}스텝",
            rmse(&est, &truth),
            lag_steps(&est, &truth)
        );
    }
    let chosen = 0.02;
    let two_est = run_two(chosen);
    let (one_rmse, two_rmse) = (rmse(&one_est, &truth), rmse(&two_est, &truth));

    let path = plot_path("06_rate_model.svg");
    let root = SVGBackend::new(&path, (900, 720)).into_drawing_area();
    root.fill(&WHITE)?;
    let (top, bottom) = root.split_vertically(400);
    let xs = || (0..steps).map(|i| i as f64);

    let mut chart = ChartBuilder::on(&top)
        .caption(
            "온도 추정: 1상태 필터와 2상태(온도 + 변화율) 필터",
            (FONT, 20),
        )
        .margin(12)
        .x_label_area_size(34)
        .y_label_area_size(52)
        .build_cartesian_2d(0.0..steps as f64, 14.0..26.0)?;
    chart
        .configure_mesh()
        .light_line_style(TRANSPARENT)
        .x_label_formatter(&|v| format!("{v:.0}"))
        .y_label_formatter(&|v| format!("{v:.0}"))
        .x_desc("스텝")
        .y_desc("온도 [°C]")
        .draw()?;
    chart
        .draw_series(
            xs().zip(&measurements)
                .map(|(x, &z)| Circle::new((x, z), 2, MEAS.filled())),
        )?
        .label("측정값")
        .legend(|(x, y)| Circle::new((x + 10, y), 3, MEAS.filled()));
    chart
        .draw_series(LineSeries::new(
            xs().zip(truth.iter().copied()),
            TRUTH.stroke_width(2),
        ))?
        .label("참값")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], TRUTH.stroke_width(2)));
    chart
        .draw_series(LineSeries::new(
            xs().zip(one_est.iter().copied()),
            ACCENT.stroke_width(3),
        ))?
        .label(format!("1상태 (RMSE {one_rmse:.2} °C)"))
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], ACCENT.stroke_width(3)));
    chart
        .draw_series(LineSeries::new(
            xs().zip(two_est.iter().copied()),
            EST.stroke_width(3),
        ))?
        .label(format!("2상태 (RMSE {two_rmse:.2} °C)"))
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], EST.stroke_width(3)));
    chart
        .configure_series_labels()
        .position(SeriesLabelPosition::UpperRight)
        .background_style(WHITE.mix(0.9))
        .border_style(BLACK.mix(0.3))
        .label_font((FONT, 14))
        .draw()?;

    let mut chart = ChartBuilder::on(&bottom)
        .caption("추정 오차 (추정값 − 참값)", (FONT, 20))
        .margin(12)
        .x_label_area_size(34)
        .y_label_area_size(52)
        .build_cartesian_2d(0.0..steps as f64, -1.6..1.6)?;
    chart
        .configure_mesh()
        .light_line_style(TRANSPARENT)
        .x_label_formatter(&|v| format!("{v:.0}"))
        .x_desc("스텝")
        .y_desc("오차 [°C]")
        .draw()?;
    for (est, color) in [(&one_est, ACCENT), (&two_est, EST)] {
        chart.draw_series(LineSeries::new(
            xs().zip(est.iter().zip(&truth).map(|(e, t)| e - t)),
            color.stroke_width(2),
        ))?;
    }
    chart.draw_series(LineSeries::new(
        [(0.0, 0.0), (steps as f64, 0.0)],
        TRUTH.mix(0.5),
    ))?;

    root.present()?;
    println!("그래프 저장: {}", path.display());
    Ok(())
}
