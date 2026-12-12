//! 예제 9: 제어 입력. 모터에 준 가속 명령을 알고 있을 때 예측식에 B·u 항을 넣는다.
//!
//! 수레가 "가속 → 등속 → 감속" 명령을 받아 움직이고, 위치만 잡음과 함께 측정된다.
//! 명령을 모르는 필터는 가속을 잡음으로 취급해야 하고, 명령을 아는 필터는 예측에 바로 반영한다.
//!
//! 실행: `cargo run --example control`

mod common;

use common::*;
use kalman_rs::KalmanFilter;
use nalgebra::{Matrix1, Matrix1x2, Matrix2, Vector1, Vector2};
use plotters::prelude::*;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let dt: f64 = 0.1;
    let steps = 300; // 30초
    let sensor_sigma: f64 = 1.0; // 위치 센서 잡음 [m]
    let disturbance_sigma: f64 = 0.05; // 명령 외에 수레가 받는 작은 무작위 가속도 [m/s²]

    // 가속 명령 [m/s²]: 5초 가속, 10초 등속, 5초 감속, 이후 정지
    let command = |k: usize| match k as f64 * dt {
        t if t < 5.0 => 1.0,
        t if t < 15.0 => 0.0,
        t if t < 20.0 => -1.0,
        _ => 0.0,
    };

    let f = Matrix2::new(1.0, dt, 0.0, 1.0);
    let b = Vector2::new(dt * dt / 2.0, dt); // 가속도가 위치와 속도에 미치는 영향
    let h = Matrix1x2::new(1.0, 0.0);
    let q_shape = Matrix2::new(
        dt.powi(4) / 4.0,
        dt.powi(3) / 2.0,
        dt.powi(3) / 2.0,
        dt.powi(2),
    );
    let r = Matrix1::new(sensor_sigma.powi(2));

    // 참 운동과 측정값
    let mut noise = Gaussian::new(77);
    let mut state = Vector2::zeros();
    let (mut truth, mut measurements) = (Vec::new(), Vec::new());
    for k in 0..steps {
        state = f * state + b * (command(k) + noise.sample(disturbance_sigma));
        truth.push(state);
        measurements.push(state[0] + noise.sample(sensor_sigma));
    }

    // 필터 A: 명령을 모른다. 최대 1 m/s²의 가속을 Q로 감당해야 한다.
    let mut blind = KalmanFilter::<2, 1>::new(
        Vector2::zeros(),
        Matrix2::identity(),
        f,
        h,
        q_shape * 1.0,
        r,
    );
    // 필터 B: 명령을 안다. Q에는 작은 외란만 남는다.
    let mut informed = KalmanFilter::<2, 1>::new(
        Vector2::zeros(),
        Matrix2::identity(),
        f,
        h,
        q_shape * disturbance_sigma.powi(2),
        r,
    );
    let (mut blind_est, mut informed_est) = (Vec::new(), Vec::new());
    for (k, &z) in measurements.iter().enumerate() {
        blind.predict();
        blind.update(&Vector1::new(z))?;
        blind_est.push(blind.x);

        informed.predict_with_control(&b, &Vector1::new(command(k)));
        informed.update(&Vector1::new(z))?;
        informed_est.push(informed.x);
    }

    let col = |v: &[Vector2<f64>], i: usize| v.iter().map(|s| s[i]).collect::<Vec<_>>();
    let meas_rmse = rmse(&measurements, &col(&truth, 0));
    println!(
        "위치 RMSE  측정값 {meas_rmse:.3} m, 명령 모름 {:.3} m, 명령 앎 {:.3} m",
        rmse(&col(&blind_est, 0), &col(&truth, 0)),
        rmse(&col(&informed_est, 0), &col(&truth, 0))
    );
    println!(
        "속도 RMSE  명령 모름 {:.3} m/s, 명령 앎 {:.3} m/s",
        rmse(&col(&blind_est, 1), &col(&truth, 1)),
        rmse(&col(&informed_est, 1), &col(&truth, 1))
    );
    println!(
        "마지막 위치 σ  명령 모름 {:.3} m, 명령 앎 {:.3} m",
        blind.p[(0, 0)].sqrt(),
        informed.p[(0, 0)].sqrt()
    );

    let path = plot_path("09_control.svg");
    let root = SVGBackend::new(&path, (900, 760)).into_drawing_area();
    root.fill(&WHITE)?;
    let (top, bottom) = root.split_vertically(380);
    let ts = || (0..steps).map(|k| (k + 1) as f64 * dt);

    let mut chart = ChartBuilder::on(&top)
        .caption("속도 추정: 가속 명령을 모를 때와 알 때", (FONT, 20))
        .margin(12)
        .x_label_area_size(34)
        .y_label_area_size(52)
        .build_cartesian_2d(0.0..steps as f64 * dt, -1.5..7.0)?;
    chart
        .configure_mesh()
        .light_line_style(TRANSPARENT)
        .x_label_formatter(&|v| format!("{v:.0}"))
        .x_desc("시간 [s]")
        .y_desc("속도 [m/s]")
        .draw()?;
    chart
        .draw_series(LineSeries::new(
            ts().zip(col(&truth, 1)),
            TRUTH.stroke_width(2),
        ))?
        .label("참값")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], TRUTH.stroke_width(2)));
    chart
        .draw_series(LineSeries::new(
            ts().zip(col(&blind_est, 1)),
            ACCENT.stroke_width(3),
        ))?
        .label("명령을 모르는 필터 (Q로 감당)")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], ACCENT.stroke_width(3)));
    chart
        .draw_series(LineSeries::new(
            ts().zip(col(&informed_est, 1)),
            EST.stroke_width(3),
        ))?
        .label("명령을 아는 필터 (B·u)")
        .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], EST.stroke_width(3)));
    chart
        .configure_series_labels()
        .position(SeriesLabelPosition::UpperRight)
        .background_style(WHITE.mix(0.9))
        .border_style(BLACK.mix(0.3))
        .label_font((FONT, 14))
        .draw()?;

    let mut chart = ChartBuilder::on(&bottom)
        .caption("위치 오차 (추정값 − 참값)", (FONT, 20))
        .margin(12)
        .x_label_area_size(34)
        .y_label_area_size(52)
        .build_cartesian_2d(0.0..steps as f64 * dt, -3.0..3.0)?;
    chart
        .configure_mesh()
        .light_line_style(TRANSPARENT)
        .x_label_formatter(&|v| format!("{v:.0}"))
        .x_desc("시간 [s]")
        .y_desc("오차 [m]")
        .draw()?;
    chart.draw_series(
        ts().zip(measurements.iter().zip(col(&truth, 0)))
            .map(|(t, (z, x))| Circle::new((t, z - x), 2, MEAS.filled())),
    )?;
    for (est, color) in [(&blind_est, ACCENT), (&informed_est, EST)] {
        chart.draw_series(LineSeries::new(
            ts().zip(
                col(est, 0)
                    .into_iter()
                    .zip(col(&truth, 0))
                    .map(|(e, x)| e - x),
            ),
            color.stroke_width(2),
        ))?;
    }
    chart.draw_series(LineSeries::new(
        [(0.0, 0.0), (steps as f64 * dt, 0.0)],
        TRUTH.mix(0.5),
    ))?;

    root.present()?;
    println!("그래프 저장: {}", path.display());
    Ok(())
}
