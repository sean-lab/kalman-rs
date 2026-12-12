//! 예제 10: RTS 스무더. 기록을 다 모은 뒤, 나중에 들어온 측정값까지 써서 지나간 추정을 고친다.
//!
//! 수레의 위치를 40초 동안 측정하는데, 18~24초에는 센서가 끊긴다.
//! 필터는 공백 동안 예측만 하므로 점점 어긋나고, 스무더는 공백 양쪽의 측정값으로 그 사이를 메운다.
//!
//! 실행: `cargo run --example smoother`

mod common;

use common::*;
use kalman_rs::KalmanFilter;
use kalman_rs::smoother::{filter_and_record, rts_smooth};
use nalgebra::{Matrix1, Matrix1x2, Matrix2, Vector1, Vector2};
use plotters::prelude::*;

const SMOOTH: RGBColor = RGBColor(5, 150, 105);

fn draw_legend<'a, DB: DrawingBackend + 'a, CT: CoordTranslate>(
    chart: &mut ChartContext<'a, DB, CT>,
) -> Result<(), Box<dyn std::error::Error>>
where
    DB::ErrorType: 'static,
{
    chart
        .configure_series_labels()
        .position(SeriesLabelPosition::UpperLeft)
        .background_style(WHITE.mix(0.9))
        .border_style(BLACK.mix(0.3))
        .label_font((FONT, 13))
        .draw()?;
    Ok(())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let dt: f64 = 0.1;
    let steps = 400; // 40초
    let accel_sigma: f64 = 0.6; // 수레가 받는 무작위 가속도 [m/s²]
    let sensor_sigma: f64 = 1.5; // 위치 센서 잡음 [m]
    let gap = 180..240; // 센서가 끊기는 구간 [스텝]

    let f = Matrix2::new(1.0, dt, 0.0, 1.0);
    let h = Matrix1x2::new(1.0, 0.0);
    let q = Matrix2::new(
        dt.powi(4) / 4.0,
        dt.powi(3) / 2.0,
        dt.powi(3) / 2.0,
        dt.powi(2),
    ) * accel_sigma.powi(2);
    let r = Matrix1::new(sensor_sigma.powi(2));

    let simulate = |seed: u64| {
        let mut noise = Gaussian::new(seed);
        let mut state = Vector2::new(0.0, 2.0);
        let (mut truth, mut measurements) = (Vec::new(), Vec::new());
        for k in 0..steps {
            let a = noise.sample(accel_sigma);
            state = f * state + Vector2::new(a * dt * dt / 2.0, a * dt);
            truth.push(state);
            let z = state[0] + noise.sample(sensor_sigma);
            measurements.push((!gap.contains(&k)).then(|| Vector1::new(z)));
        }
        (truth, measurements)
    };
    let new_filter = || {
        KalmanFilter::<2, 1>::new(
            Vector2::zeros(),
            Matrix2::new(25.0, 0.0, 0.0, 25.0),
            f,
            h,
            q,
            r,
        )
    };
    let (truth, measurements) = simulate(2024);

    // 1) 앞으로: 필터를 실행하며 기록한다.  2) 뒤로: 기록을 거꾸로 따라가며 고친다.
    let mut kf = new_filter();
    let recorded = filter_and_record(&mut kf, &measurements)?;
    let smoothed = rts_smooth(&f, &recorded)?;

    let time: Vec<f64> = (0..steps).map(|k| k as f64 * dt).collect();
    let pick = |i: usize, range: std::ops::Range<usize>| {
        let t: Vec<f64> = truth[range.clone()].iter().map(|s| s[i]).collect();
        let fl: Vec<f64> = recorded[range.clone()].iter().map(|s| s.x[i]).collect();
        let sm: Vec<f64> = smoothed[range].iter().map(|s| s.x[i]).collect();
        (rmse(&fl, &t), rmse(&sm, &t))
    };
    println!("그래프에 그린 한 번의 실행:      필터      스무더");
    for (label, i, range) in [
        ("위치 RMSE, 전체  [m]  ", 0, 20..steps),
        ("위치 RMSE, 공백  [m]  ", 0, gap.clone()),
        ("속도 RMSE, 전체  [m/s]", 1, 20..steps),
        ("속도 RMSE, 공백  [m/s]", 1, gap.clone()),
    ] {
        let (a, b) = pick(i, range);
        println!(
            "{label} {a:.3}    {b:.3}   ({:+.0}%)",
            100.0 * (b / a - 1.0)
        );
    }
    let sigma_f: Vec<f64> = recorded.iter().map(|s| s.p[(0, 0)].sqrt()).collect();
    let sigma_s: Vec<f64> = smoothed.iter().map(|s| s.p[(0, 0)].sqrt()).collect();
    let peak = |v: &[f64]| {
        gap.clone()
            .map(|k| (k, v[k]))
            .fold((0, 0.0), |a, b| if b.1 > a.1 { b } else { a })
    };
    let (kf_peak, sf) = peak(&sigma_f);
    let (ks_peak, ss) = peak(&sigma_s);
    println!(
        "공백 중 위치 σ의 최댓값: 필터 {sf:.2} m ({:.1}초), 스무더 {ss:.2} m ({:.1}초)",
        kf_peak as f64 * dt,
        ks_peak as f64 * dt
    );
    println!(
        "평상시 위치 σ (10초 시점): 필터 {:.2} m, 스무더 {:.2} m",
        sigma_f[100], sigma_s[100]
    );

    // 한 번의 실행은 운에 좌우되므로 300번 반복한 평균도 본다.
    let runs = 300;
    let mut sq = [[0.0_f64; 2]; 4]; // [전체 위치, 공백 위치, 전체 속도, 공백 속도] × [필터, 스무더]
    for seed in 1..=runs {
        let (truth, measurements) = simulate(seed);
        let mut kf = new_filter();
        let recorded = filter_and_record(&mut kf, &measurements)?;
        let smoothed = rts_smooth(&f, &recorded)?;
        for k in 20..steps {
            for i in 0..2 {
                let ef = (recorded[k].x[i] - truth[k][i]).powi(2);
                let es = (smoothed[k].x[i] - truth[k][i]).powi(2);
                sq[2 * i][0] += ef / (steps - 20) as f64;
                sq[2 * i][1] += es / (steps - 20) as f64;
                if gap.contains(&k) {
                    sq[2 * i + 1][0] += ef / gap.len() as f64;
                    sq[2 * i + 1][1] += es / gap.len() as f64;
                }
            }
        }
    }
    println!("{runs}번 반복한 평균:");
    for (label, row) in [
        "위치 RMSE, 전체  [m]  ",
        "위치 RMSE, 공백  [m]  ",
        "속도 RMSE, 전체  [m/s]",
        "속도 RMSE, 공백  [m/s]",
    ]
    .iter()
    .zip(&sq)
    {
        let (a, b) = ((row[0] / runs as f64).sqrt(), (row[1] / runs as f64).sqrt());
        println!(
            "{label} {a:.3}    {b:.3}   ({:+.0}%)",
            100.0 * (b / a - 1.0)
        );
    }

    let path = plot_path("10_smoother.svg");
    let root = SVGBackend::new(&path, (900, 900)).into_drawing_area();
    root.fill(&WHITE)?;
    let panels = root.split_evenly((3, 1));
    let (g0, g1) = (gap.start as f64 * dt, gap.end as f64 * dt);
    let t_end = steps as f64 * dt;
    // 위: 위치 오차 (추정 − 참값)
    {
        let err = |v: Vec<f64>| -> Vec<(f64, f64)> {
            v.iter()
                .zip(&truth)
                .zip(&time)
                .map(|((e, t), &tt)| (tt, e - t[0]))
                .collect()
        };
        let mut chart = ChartBuilder::on(&panels[0])
            .caption(
                "위치 오차 (추정 − 참값). 회색 띠는 센서가 끊긴 구간",
                (FONT, 18),
            )
            .margin(12)
            .x_label_area_size(32)
            .y_label_area_size(52)
            .build_cartesian_2d(0.0..t_end, -6.0..6.0)?;
        chart
            .configure_mesh()
            .light_line_style(TRANSPARENT)
            .x_desc("시간 [s]")
            .y_desc("오차 [m]")
            .draw()?;
        chart.draw_series(std::iter::once(Rectangle::new(
            [(g0, -6.0), (g1, 6.0)],
            MEAS.mix(0.18).filled(),
        )))?;
        chart
            .draw_series(
                measurements
                    .iter()
                    .zip(&truth)
                    .zip(&time)
                    .filter_map(|((z, t), &tt)| {
                        z.map(|z| Circle::new((tt, z[0] - t[0]), 2, MEAS.mix(0.6).filled()))
                    }),
            )?
            .label("측정값")
            .legend(|(x, y)| Circle::new((x + 10, y), 3, MEAS.filled()));
        chart
            .draw_series(LineSeries::new(
                err(recorded.iter().map(|s| s.x[0]).collect()),
                EST.stroke_width(2),
            ))?
            .label("필터")
            .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], EST.stroke_width(2)));
        chart
            .draw_series(LineSeries::new(
                err(smoothed.iter().map(|s| s.x[0]).collect()),
                SMOOTH.stroke_width(2),
            ))?
            .label("스무더")
            .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], SMOOTH.stroke_width(2)));
        draw_legend(&mut chart)?;
    }
    // 가운데: 속도
    {
        let series = |v: Vec<f64>| -> Vec<(f64, f64)> { time.iter().copied().zip(v).collect() };
        let (lo, hi) = truth
            .iter()
            .fold((f64::MAX, f64::MIN), |(a, b), s| (a.min(s[1]), b.max(s[1])));
        let mut chart = ChartBuilder::on(&panels[1])
            .caption("속도 (측정하지 않는 상태)", (FONT, 18))
            .margin(12)
            .x_label_area_size(32)
            .y_label_area_size(52)
            .build_cartesian_2d(0.0..t_end, lo - 2.0..hi + 2.0)?;
        chart
            .configure_mesh()
            .light_line_style(TRANSPARENT)
            .x_desc("시간 [s]")
            .y_desc("속도 [m/s]")
            .draw()?;
        chart.draw_series(std::iter::once(Rectangle::new(
            [(g0, lo - 2.0), (g1, hi + 2.0)],
            MEAS.mix(0.18).filled(),
        )))?;
        chart
            .draw_series(LineSeries::new(
                series(truth.iter().map(|s| s[1]).collect()),
                TRUTH.stroke_width(2),
            ))?
            .label("참값")
            .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], TRUTH.stroke_width(2)));
        chart
            .draw_series(LineSeries::new(
                series(recorded.iter().map(|s| s.x[1]).collect()),
                EST.stroke_width(2),
            ))?
            .label("필터")
            .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], EST.stroke_width(2)));
        chart
            .draw_series(LineSeries::new(
                series(smoothed.iter().map(|s| s.x[1]).collect()),
                SMOOTH.stroke_width(2),
            ))?
            .label("스무더")
            .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], SMOOTH.stroke_width(2)));
        draw_legend(&mut chart)?;
    }
    // 아래: 위치의 불확실성
    {
        let top = sf * 1.1;
        let mut chart = ChartBuilder::on(&panels[2])
            .caption(
                "위치의 불확실성 σ. 필터는 공백의 끝에서, 스무더는 가운데에서 가장 크다",
                (FONT, 18),
            )
            .margin(12)
            .x_label_area_size(32)
            .y_label_area_size(52)
            .build_cartesian_2d(0.0..t_end, 0.0..top)?;
        chart
            .configure_mesh()
            .light_line_style(TRANSPARENT)
            .x_desc("시간 [s]")
            .y_desc("σ [m]")
            .draw()?;
        chart.draw_series(std::iter::once(Rectangle::new(
            [(g0, 0.0), (g1, top)],
            MEAS.mix(0.18).filled(),
        )))?;
        chart
            .draw_series(LineSeries::new(
                time.iter().copied().zip(sigma_f.iter().copied()),
                EST.stroke_width(2),
            ))?
            .label("필터")
            .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], EST.stroke_width(2)));
        chart
            .draw_series(LineSeries::new(
                time.iter().copied().zip(sigma_s.iter().copied()),
                SMOOTH.stroke_width(2),
            ))?
            .label("스무더")
            .legend(|(x, y)| PathElement::new(vec![(x, y), (x + 20, y)], SMOOTH.stroke_width(2)));
        draw_legend(&mut chart)?;
    }
    root.present()?;
    println!("그래프 저장: {}", path.display());
    Ok(())
}
