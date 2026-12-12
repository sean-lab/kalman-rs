//! 예제 11: 적응형 튜닝. NIS를 보고 필터가 Q를 스스로 조정한다.
//!
//! 수레가 60초 동안 움직이는데, 20~35초에만 크게 흔들린다(무작위 가속도가 0.1 → 3 m/s²).
//! Q를 조용한 구간에 맞추면 흔들릴 때 놓치고, 흔들리는 구간에 맞추면 조용할 때 잡음을 따라간다.
//! 적응형 필터는 최근 NIS의 평균으로 Q의 배율을 올리고 내린다. 같은 문제를 IMM으로도 풀어 비교한다.
//!
//! 실행: `cargo run --release --example adaptive`

mod common;

use common::*;
use kalman_rs::adaptive::NisAdaptiveScale;
use kalman_rs::consistency::nis;
use kalman_rs::{Imm, KalmanFilter, ModeStep};
use nalgebra::{Matrix1, Matrix1x2, Matrix2, Vector1, Vector2};
use plotters::prelude::*;

const ADAPT: RGBColor = RGBColor(5, 150, 105);
const DT: f64 = 0.1;
const STEPS: usize = 600;
const QUIET: f64 = 0.1; // 조용한 구간의 무작위 가속도 [m/s²]
const ROUGH: f64 = 3.0; // 흔들리는 구간의 무작위 가속도 [m/s²]
const SENSOR: f64 = 1.0; // 위치 센서 잡음 [m]
const ROUGH_FROM: usize = 200;
const ROUGH_TO: usize = 350;

fn true_accel_sigma(k: usize) -> f64 {
    if (ROUGH_FROM..ROUGH_TO).contains(&k) {
        ROUGH
    } else {
        QUIET
    }
}

/// 한 번의 실행 결과: 필터 다섯 개의 위치 오차와, 적응형 필터의 Q 배율.
struct Run {
    errors: [Vec<f64>; 5],
    scale: Vec<f64>,
    /// IMM이 계산한 "흔들림" 모드의 확률
    rough_probability: Vec<f64>,
}

fn run(seed: u64) -> Result<Run, Box<dyn std::error::Error>> {
    let f = Matrix2::new(1.0, DT, 0.0, 1.0);
    let h = Matrix1x2::new(1.0, 0.0);
    let q_shape = Matrix2::new(
        DT.powi(4) / 4.0,
        DT.powi(3) / 2.0,
        DT.powi(3) / 2.0,
        DT.powi(2),
    );
    let r = Matrix1::new(SENSOR.powi(2));
    let new_filter = |accel: f64| {
        KalmanFilter::<2, 1>::new(
            Vector2::zeros(),
            Matrix2::identity() * 4.0,
            f,
            h,
            q_shape * accel.powi(2),
            r,
        )
    };
    // 0: Q를 조용한 구간에 고정, 1: 흔들리는 구간에 고정, 2: 적응형, 3: 구간을 미리 아는 필터(비교 기준)
    let mut filters = [
        new_filter(QUIET),
        new_filter(ROUGH),
        new_filter(QUIET),
        new_filter(QUIET),
    ];
    // 배율 1이 조용한 구간의 Q다. 창 8스텝, 이득 0.35, 배율 범위 1 ~ 3000.
    // 배율 1이 조용한 구간의 Q다. 창 5스텝, 이득 1.0, 배율 범위 1 ~ 3000.
    let mut adaptive = NisAdaptiveScale::new(1, 5, 1.0, 1.0, 3000.0);
    // 4: IMM. "조용함"과 "흔들림" 두 모드를 함께 돌리고, 어느 쪽이 측정값을 더 잘 설명하는지로 가중한다.
    let mut imm = Imm::<2, 1, 2>::new(Vector2::zeros(), Matrix2::identity() * 4.0, r, [0.9, 0.1]);
    let transition = [[0.98, 0.02], [0.02, 0.98]]; // 한 스텝에 모드가 바뀔 확률 2%
    let modes = [
        ModeStep {
            f,
            q: q_shape * QUIET.powi(2),
        },
        ModeStep {
            f,
            q: q_shape * ROUGH.powi(2),
        },
    ];

    let mut noise = Gaussian::new(seed);
    let mut state = Vector2::new(0.0, 1.0);
    let mut out = Run {
        errors: Default::default(),
        scale: Vec::with_capacity(STEPS),
        rough_probability: Vec::with_capacity(STEPS),
    };
    for k in 0..STEPS {
        let a = noise.sample(true_accel_sigma(k));
        state = f * state + Vector2::new(a * DT * DT / 2.0, a * DT);
        let z = Vector1::new(state[0] + noise.sample(SENSOR));

        filters[2].q = q_shape * QUIET.powi(2) * adaptive.scale();
        filters[3].q = q_shape * true_accel_sigma(k).powi(2);
        out.scale.push(adaptive.scale());
        for (i, kf) in filters.iter_mut().enumerate() {
            kf.predict();
            if i == 2 {
                let (y, s) = kf.innovation(&z);
                adaptive.observe(nis(&y, &s).expect("S는 양수"));
            }
            kf.update(&z)?;
            out.errors[i].push(kf.x[0] - state[0]);
        }
        imm.predict(&transition, &modes);
        imm.update(&z, |x| h * x, |_| h, |z, zp| z - zp)?;
        out.errors[4].push(imm.estimate().0[0] - state[0]);
        out.rough_probability.push(imm.mu[1]);
    }
    Ok(out)
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let names = [
        "Q 고정 (조용한 구간 기준)",
        "Q 고정 (흔들리는 구간 기준)",
        "적응형 (NIS로 Q 조정)",
        "구간을 미리 아는 필터",
        "IMM (두 모드를 함께)",
    ];
    // 구간별 RMSE를 300번 반복해 평균한다. 초기 수렴 5초는 뺀다.
    let runs = 300;
    let phases = [
        ("조용함 (5~20초)", 50..ROUGH_FROM),
        ("흔들림 (20~35초)", ROUGH_FROM..ROUGH_TO),
        ("다시 조용함 (35~60초)", ROUGH_TO..STEPS),
        ("전체", 50..STEPS),
    ];
    let mut sq = [[0.0_f64; 5]; 4];
    let mut rise = Vec::new(); // 흔들림이 시작된 뒤 배율이 100을 넘기까지 걸린 시간
    let mut fall = Vec::new(); // 흔들림이 끝난 뒤 배율이 10 밑으로 내려오기까지 걸린 시간
    for seed in 1..=runs {
        let result = run(seed)?;
        for (p, (_, range)) in phases.iter().enumerate() {
            for (i, e) in result.errors.iter().enumerate() {
                sq[p][i] +=
                    e[range.clone()].iter().map(|v| v * v).sum::<f64>() / range.len() as f64;
            }
        }
        if let Some(k) = (ROUGH_FROM..ROUGH_TO).find(|&k| result.scale[k] > 100.0) {
            rise.push((k - ROUGH_FROM) as f64 * DT);
        }
        if let Some(k) = (ROUGH_TO..STEPS).find(|&k| result.scale[k] < 10.0) {
            fall.push((k - ROUGH_TO) as f64 * DT);
        }
    }
    println!("위치 RMSE [m], {runs}번 반복 평균 (센서 잡음 {SENSOR} m)");
    print!("{:<24}", "");
    for (phase, _) in &phases {
        print!("{phase:<16}");
    }
    println!();
    for (i, name) in names.iter().enumerate() {
        print!("{name:<20}");
        for row in &sq {
            print!("{:<16.3}", (row[i] / runs as f64).sqrt());
        }
        println!();
    }
    let median = |v: &mut Vec<f64>| {
        v.sort_by(f64::total_cmp);
        v[v.len() / 2]
    };
    println!(
        "배율이 올라가는 데 걸린 시간(중앙값): {:.1}초 ({}회 중 {}회 도달)",
        median(&mut rise),
        runs,
        rise.len()
    );
    println!(
        "배율이 내려오는 데 걸린 시간(중앙값): {:.1}초 ({}회 중 {}회 도달)",
        median(&mut fall),
        runs,
        fall.len()
    );

    // 그래프는 한 번의 실행(시드 7)을 그린다.
    let shown = run(7)?;
    let time: Vec<f64> = (0..STEPS).map(|k| k as f64 * DT).collect();
    let (t0, t1) = (ROUGH_FROM as f64 * DT, ROUGH_TO as f64 * DT);
    let t_end = STEPS as f64 * DT;
    let path = plot_path("11_adaptive.svg");
    let root = SVGBackend::new(&path, (900, 1120)).into_drawing_area();
    root.fill(&WHITE)?;
    let (upper, rest) = root.split_vertically(560);
    let (lower, bottom) = rest.split_vertically(280);
    let panels = upper.split_evenly((2, 1));
    let colors = [EST, ACCENT, ADAPT];
    for (panel, picks, title) in [
        (
            &panels[0],
            vec![0, 2],
            "위치 오차: 조용한 구간에 맞춘 고정 Q는 흔들릴 때 크게 어긋난다",
        ),
        (
            &panels[1],
            vec![1, 2],
            "위치 오차: 흔들리는 구간에 맞춘 고정 Q는 조용할 때 잡음을 따라간다",
        ),
    ] {
        let mut chart = ChartBuilder::on(panel)
            .caption(title, (FONT, 18))
            .margin(12)
            .x_label_area_size(32)
            .y_label_area_size(52)
            .build_cartesian_2d(0.0..t_end, -4.0..4.0)?;
        chart
            .configure_mesh()
            .light_line_style(TRANSPARENT)
            .x_desc("시간 [s]")
            .y_desc("오차 [m]")
            .draw()?;
        chart.draw_series(std::iter::once(Rectangle::new(
            [(t0, -4.0), (t1, 4.0)],
            MEAS.mix(0.18).filled(),
        )))?;
        for i in picks {
            let color = colors[i];
            chart
                .draw_series(LineSeries::new(
                    time.iter().copied().zip(shown.errors[i].iter().copied()),
                    color.stroke_width(2),
                ))?
                .label(names[i])
                .legend(move |(x, y)| {
                    PathElement::new(vec![(x, y), (x + 20, y)], color.stroke_width(2))
                });
        }
        chart
            .configure_series_labels()
            .position(SeriesLabelPosition::UpperLeft)
            .background_style(WHITE.mix(0.9))
            .border_style(BLACK.mix(0.3))
            .label_font((FONT, 13))
            .draw()?;
    }
    {
        let ideal = (ROUGH / QUIET).powi(2);
        let mut chart = ChartBuilder::on(&lower)
            .caption(
                "적응형 필터의 Q 배율 (로그 눈금). 회색 띠는 흔들리는 구간",
                (FONT, 18),
            )
            .margin(12)
            .x_label_area_size(32)
            .y_label_area_size(52)
            .build_cartesian_2d(0.0..t_end, (0.5..5000.0).log_scale())?;
        chart
            .configure_mesh()
            .light_line_style(TRANSPARENT)
            .x_desc("시간 [s]")
            .y_desc("Q 배율")
            .draw()?;
        chart.draw_series(std::iter::once(Rectangle::new(
            [(t0, 0.5), (t1, 5000.0)],
            MEAS.mix(0.18).filled(),
        )))?;
        chart
            .draw_series(LineSeries::new(
                (0..STEPS).map(|k| {
                    (
                        k as f64 * DT,
                        if (ROUGH_FROM..ROUGH_TO).contains(&k) {
                            ideal
                        } else {
                            1.0
                        },
                    )
                }),
                TRUTH.mix(0.7).stroke_width(2),
            ))?
            .label("실제 값에 해당하는 배율")
            .legend(|(x, y)| {
                PathElement::new(vec![(x, y), (x + 20, y)], TRUTH.mix(0.7).stroke_width(2))
            });
        chart
            .draw_series(LineSeries::new(
                time.iter().copied().zip(shown.scale.iter().copied()),
                ADAPT.stroke_width(2),
            ))?
            .label("적응형 필터가 쓴 배율")
            .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], ADAPT.stroke_width(2)));
        chart
            .configure_series_labels()
            .position(SeriesLabelPosition::UpperLeft)
            .background_style(WHITE.mix(0.9))
            .border_style(BLACK.mix(0.3))
            .label_font((FONT, 13))
            .draw()?;
    }
    {
        let mut chart = ChartBuilder::on(&bottom)
            .caption(
                "IMM이 계산한 \"흔들림\" 모드의 확률. Q를 고르는 대신 두 필터의 결과를 이 확률로 섞는다",
                (FONT, 18),
            )
            .margin(12)
            .x_label_area_size(32)
            .y_label_area_size(52)
            .build_cartesian_2d(0.0..t_end, 0.0..1.0)?;
        chart
            .configure_mesh()
            .light_line_style(TRANSPARENT)
            .x_desc("시간 [s]")
            .y_desc("확률")
            .draw()?;
        chart.draw_series(std::iter::once(Rectangle::new(
            [(t0, 0.0), (t1, 1.0)],
            MEAS.mix(0.18).filled(),
        )))?;
        chart.draw_series(LineSeries::new(
            time.iter()
                .copied()
                .zip(shown.rough_probability.iter().copied()),
            RGBColor(124, 58, 237).stroke_width(2),
        ))?;
    }
    root.present()?;
    println!("그래프 저장: {}", path.display());
    Ok(())
}
