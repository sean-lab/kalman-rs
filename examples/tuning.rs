//! 예제 3: Q를 바꾸면 필터가 어떻게 달라지는지 비교한다.
//!
//! 천천히 변하는 온도를 같은 측정값으로 세 번 추정한다. R은 고정하고 Q만 바꾼다.
//!
//! 실행: `cargo run --example tuning`

mod common;

use common::*;
use kalman_rs::Kalman1D;
use plotters::prelude::*;
use std::f64::consts::TAU;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let steps = 300;
    let sensor_sigma = 1.0; // 온도계 잡음 [°C]

    // 참값: 20°C를 중심으로 주기 150스텝, 진폭 3°C로 오르내린다.
    let truth: Vec<f64> = (0..steps)
        .map(|k| 20.0 + 3.0 * (TAU * k as f64 / 150.0).sin())
        .collect();
    let mut noise = Gaussian::new(2024);
    let measurements: Vec<f64> = truth
        .iter()
        .map(|t| t + noise.sample(sensor_sigma))
        .collect();

    let cases = [
        (
            1e-5,
            "Q = 0.00001 (너무 작음): 매끄럽지만 변화를 못 따라간다",
        ),
        (1e-1, "Q = 0.1 (적당함): 잡음은 걸러내고 변화는 따라간다"),
        (10.0, "Q = 10 (너무 큼): 측정값을 거의 그대로 따라간다"),
    ];

    let path = plot_path("03_tuning.svg");
    let root = SVGBackend::new(&path, (900, 900)).into_drawing_area();
    root.fill(&WHITE)?;
    let panels = root.split_evenly((cases.len(), 1));

    println!("측정값 RMSE: {:.3} °C", rmse(&measurements, &truth));
    for ((q, title), panel) in cases.iter().zip(&panels) {
        let mut kf = Kalman1D::new(measurements[0], 1.0, *q, sensor_sigma * sensor_sigma);
        let mut gain = 0.0;
        let estimates: Vec<f64> = measurements
            .iter()
            .map(|&z| {
                kf.predict();
                gain = kf.update(z);
                kf.x
            })
            .collect();
        let err = rmse(&estimates, &truth);
        println!("Q = {q:<8} → 추정 RMSE {err:.3} °C, 정상 상태 K = {gain:.4}");

        let xs = || (0..steps).map(|i| i as f64);
        let mut chart = ChartBuilder::on(panel)
            .caption(format!("{title}  [RMSE {err:.2} °C]"), (FONT, 18))
            .margin(12)
            .x_label_area_size(32)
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
                xs().zip(estimates.iter().copied()),
                EST.stroke_width(3),
            ))?
            .label("칼만 추정값")
            .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], EST.stroke_width(3)));
        chart
            .configure_series_labels()
            .position(SeriesLabelPosition::UpperRight)
            .background_style(WHITE.mix(0.9))
            .border_style(BLACK.mix(0.3))
            .label_font((FONT, 13))
            .draw()?;
    }

    root.present()?;
    println!("그래프 저장: {}", path.display());
    Ok(())
}
