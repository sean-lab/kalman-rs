//! 예제 1: 잡음 섞인 전압계로 일정한 전압을 추정한다 (1차원 칼만 필터).
//!
//! 실행: `cargo run --example constant`

mod common;

use common::*;
use kalman_rs::Kalman1D;
use plotters::prelude::*;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // ── 1. 시뮬레이션 설정 ──────────────────────────────────────────
    let true_voltage = 5.0; // 실제 전압 [V]
    let sensor_sigma = 0.4; // 전압계 잡음 표준편차 [V]
    let steps = 100;

    let mut noise = Gaussian::new(7);
    let measurements: Vec<f64> = (0..steps)
        .map(|_| true_voltage + noise.sample(sensor_sigma))
        .collect();

    // ── 2. 필터 실행 ────────────────────────────────────────────────
    // 초기 추정은 일부러 틀리게(4 V) 잡고, 그만큼 P를 크게 둔다.
    // 전압은 변하지 않으므로 Q는 아주 작게, R은 센서 분산 그대로.
    let mut kf = Kalman1D::new(4.0, 1.0, 1e-5, sensor_sigma * sensor_sigma);

    let mut estimates = Vec::with_capacity(steps);
    let mut sigmas = Vec::with_capacity(steps);
    let mut gains = Vec::with_capacity(steps);
    for &z in &measurements {
        kf.predict();
        let k = kf.update(z);
        estimates.push(kf.x);
        sigmas.push(kf.p.sqrt());
        gains.push(k);
    }

    // ── 3. 수치 결과 ────────────────────────────────────────────────
    let truth = vec![true_voltage; steps];
    println!("측정값 RMSE      : {:.4} V", rmse(&measurements, &truth));
    println!("추정값 RMSE      : {:.4} V", rmse(&estimates, &truth));
    println!("마지막 추정값    : {:.4} V (±{:.4})", kf.x, kf.p.sqrt());
    println!(
        "칼만 이득 K      : 첫 스텝 {:.3} → 마지막 {:.4}",
        gains[0],
        gains[steps - 1]
    );

    // ── 4. 그래프 ───────────────────────────────────────────────────
    let path = plot_path("01_constant.svg");
    let root = SVGBackend::new(&path, (900, 720)).into_drawing_area();
    root.fill(&WHITE)?;
    let (top, bottom) = root.split_vertically(440);
    let xs = || (0..steps).map(|i| i as f64);

    let mut chart = ChartBuilder::on(&top)
        .caption("일정한 전압 추정: 측정값과 칼만 필터 추정값", (FONT, 20))
        .margin(12)
        .x_label_area_size(36)
        .y_label_area_size(52)
        .build_cartesian_2d(0.0..steps as f64, 3.8..6.2)?;
    chart
        .configure_mesh()
        .light_line_style(TRANSPARENT)
        .x_label_formatter(&|v| format!("{v:.0}"))
        .x_desc("스텝")
        .y_desc("전압 [V]")
        .draw()?;

    // 추정값 ±2σ 띠: 필터가 스스로 생각하는 불확실성
    let upper = xs()
        .zip(&estimates)
        .zip(&sigmas)
        .map(|((x, e), s)| (x, e + 2.0 * s));
    let lower = xs()
        .zip(&estimates)
        .zip(&sigmas)
        .map(|((x, e), s)| (x, e - 2.0 * s));
    let band: Vec<(f64, f64)> = upper
        .chain(lower.collect::<Vec<_>>().into_iter().rev())
        .collect();
    chart
        .draw_series(std::iter::once(Polygon::new(band, EST.mix(0.15))))?
        .label("추정값 ±2σ")
        .legend(|(x, y)| Rectangle::new([(x, y - 5), (x + 20, y + 5)], EST.mix(0.15).filled()));
    chart
        .draw_series(
            xs().zip(&measurements)
                .map(|(x, &z)| Circle::new((x, z), 3, MEAS.filled())),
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
        .label_font((FONT, 14))
        .draw()?;

    let mut chart = ChartBuilder::on(&bottom)
        .caption("칼만 이득 K와 추정 표준편차 √P (로그 축)", (FONT, 20))
        .margin(12)
        .x_label_area_size(36)
        .y_label_area_size(52)
        .build_cartesian_2d(0.0..steps as f64, (0.005..1.2).log_scale())?;
    chart
        .configure_mesh()
        .light_line_style(TRANSPARENT)
        .x_label_formatter(&|v| format!("{v:.0}"))
        .x_desc("스텝")
        .draw()?;
    chart
        .draw_series(LineSeries::new(
            xs().zip(gains.iter().copied()),
            ACCENT.stroke_width(3),
        ))?
        .label("칼만 이득 K")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], ACCENT.stroke_width(3)));
    chart
        .draw_series(LineSeries::new(
            xs().zip(sigmas.iter().copied()),
            EST.stroke_width(3),
        ))?
        .label("√P [V]")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], EST.stroke_width(3)));
    chart
        .configure_series_labels()
        .position(SeriesLabelPosition::UpperRight)
        .background_style(WHITE.mix(0.9))
        .border_style(BLACK.mix(0.3))
        .label_font((FONT, 14))
        .draw()?;

    root.present()?;
    println!("그래프 저장      : {}", path.display());
    Ok(())
}
