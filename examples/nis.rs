//! 예제 8: 잔차 검증 (NIS). 참값 없이 잔차만 보고 Q와 R이 맞는지 점검한다.
//!
//! 예제 2와 같은 2차원 추적을, Q나 R을 다르게 설정한 필터 세 개로 돌린다.
//! 모델이 맞으면 NIS = yᵀ S⁻¹ y 의 평균은 측정 차원(여기서는 2)이어야 한다.
//!
//! 실행: `cargo run --example nis`

mod common;

use common::*;
use kalman_rs::KalmanFilter;
use kalman_rs::consistency::{mean_nis_bounds, nis};
use nalgebra::{Matrix2, Matrix2x4, Matrix4, Vector2, Vector4};
use plotters::prelude::*;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let dt: f64 = 0.2;
    let steps = 1500;
    let accel_sigma: f64 = 0.3; // 실제 무작위 가속도 [m/s²]
    let sensor_sigma: f64 = 2.0; // 위치 센서 잡음 [m]
    let window = 50; // NIS를 평균하는 창 [스텝]

    #[rustfmt::skip]
    let f = Matrix4::new(
        1.0, 0.0, dt,  0.0,
        0.0, 1.0, 0.0, dt,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    );
    #[rustfmt::skip]
    let h = Matrix2x4::new(
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
    );
    let (q_pp, q_pv, q_vv) = (dt.powi(4) / 4.0, dt.powi(3) / 2.0, dt.powi(2));
    #[rustfmt::skip]
    let q_true = Matrix4::new(
        q_pp, 0.0,  q_pv, 0.0,
        0.0,  q_pp, 0.0,  q_pv,
        q_pv, 0.0,  q_vv, 0.0,
        0.0,  q_pv, 0.0,  q_vv,
    ) * accel_sigma.powi(2);
    let r = Matrix2::identity() * sensor_sigma.powi(2);

    let mut noise = Gaussian::new(42);
    let mut state = Vector4::new(0.0, 0.0, 3.0, 2.0);
    let mut measurements = Vec::with_capacity(steps);
    for _ in 0..steps {
        let (ax, ay) = (noise.sample(accel_sigma), noise.sample(accel_sigma));
        state = f * state + Vector4::new(ax * dt * dt / 2.0, ay * dt * dt / 2.0, ax * dt, ay * dt);
        measurements.push(Vector2::new(
            state[0] + noise.sample(sensor_sigma),
            state[1] + noise.sample(sensor_sigma),
        ));
    }

    let (lo, hi) = mean_nis_bounds(2, window, 0.95);
    println!("창 {window}스텝의 평균 NIS가 있어야 할 95% 구간: {lo:.2} ~ {hi:.2} (기댓값 2)");
    // (Q 배율, R 배율, 설명)
    let cases = [
        (0.01, 1.0, "Q를 실제의 1/100로 설정: 필터가 자신을 과신한다"),
        (1.0, 1.0, "Q와 R을 실제와 같게 설정"),
        (
            1.0,
            4.0,
            "R을 실제의 4배로 설정: 필터가 센서를 지나치게 의심한다",
        ),
    ];

    let path = plot_path("08_nis.svg");
    let root = SVGBackend::new(&path, (900, 840)).into_drawing_area();
    root.fill(&WHITE)?;
    let panels = root.split_evenly((cases.len(), 1));
    for ((q_scale, r_scale, title), panel) in cases.iter().zip(&panels) {
        let p0 = Matrix4::from_diagonal(&Vector4::new(500.0, 500.0, 25.0, 25.0));
        let mut kf =
            KalmanFilter::<4, 2>::new(Vector4::zeros(), p0, f, h, q_true * *q_scale, r * *r_scale);
        let mut values = Vec::with_capacity(steps);
        for z in &measurements {
            kf.predict();
            // 보정하기 전의 잔차로 계산한다: "이 측정값을 얼마나 예상했는가"
            let (y, s) = kf.innovation(z);
            values.push(nis(&y, &s).expect("S는 양의 정부호"));
            kf.update(z)?;
        }
        // 초기 수렴 구간(100스텝)은 빼고 본다
        let settled = &values[100..];
        let mean = settled.iter().sum::<f64>() / settled.len() as f64;
        let averaged: Vec<(f64, f64)> = (100 + window..=steps)
            .map(|end| {
                (
                    end as f64,
                    values[end - window..end].iter().sum::<f64>() / window as f64,
                )
            })
            .collect();
        let inside = averaged
            .iter()
            .filter(|(_, v)| (lo..=hi).contains(v))
            .count() as f64
            / averaged.len() as f64;
        println!(
            "Q × {q_scale:<5} R × {r_scale:<4}: 평균 NIS {mean:.2}, 창 평균이 구간 안에 있는 비율 {:.0}%",
            100.0 * inside
        );

        let top = averaged.iter().map(|p| p.1).fold(hi, f64::max) * 1.15;
        let mut chart = ChartBuilder::on(panel)
            .caption(
                format!(
                    "{title}  [평균 NIS {mean:.2}, 구간 안 {:.0}%]",
                    100.0 * inside
                ),
                (FONT, 17),
            )
            .margin(12)
            .x_label_area_size(32)
            .y_label_area_size(52)
            .build_cartesian_2d(0.0..steps as f64, 0.0..top)?;
        chart
            .configure_mesh()
            .light_line_style(TRANSPARENT)
            .x_label_formatter(&|v| format!("{v:.0}"))
            .x_desc("스텝")
            .y_desc(format!("NIS ({window}스텝 평균)"))
            .draw()?;
        // 95% 구간을 띠로 칠한다
        chart
            .draw_series(std::iter::once(Rectangle::new(
                [(0.0, lo), (steps as f64, hi)],
                EST.mix(0.13).filled(),
            )))?
            .label("모델이 맞을 때의 95% 구간")
            .legend(|(x, y)| Rectangle::new([(x, y - 5), (x + 20, y + 5)], EST.mix(0.2).filled()));
        chart
            .draw_series(LineSeries::new(
                [(0.0, 2.0), (steps as f64, 2.0)],
                TRUTH.mix(0.6),
            ))?
            .label("기댓값 2")
            .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], TRUTH.mix(0.6)));
        chart
            .draw_series(LineSeries::new(averaged, ACCENT.stroke_width(2)))?
            .label("평균 NIS")
            .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], ACCENT.stroke_width(2)));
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
