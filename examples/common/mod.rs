//! 예제들이 함께 쓰는 도우미: 재현 가능한 가우시안 잡음, RMSE, 그래프 색상.
#![allow(dead_code)]

use plotters::style::RGBColor;
use rand::SeedableRng;
use rand::rngs::StdRng;
use rand_distr::{Distribution, Normal};
use std::path::PathBuf;

pub const TRUTH: RGBColor = RGBColor(30, 30, 30);
pub const MEAS: RGBColor = RGBColor(150, 150, 150);
pub const EST: RGBColor = RGBColor(37, 99, 235);
pub const ACCENT: RGBColor = RGBColor(217, 119, 6);
pub const FONT: &str = "sans-serif";

/// 시드가 고정된 가우시안 잡음원. 실행할 때마다 같은 그래프가 나온다.
pub struct Gaussian {
    rng: StdRng,
    normal: Normal<f64>,
}

impl Gaussian {
    pub fn new(seed: u64) -> Self {
        Self {
            rng: StdRng::seed_from_u64(seed),
            normal: Normal::new(0.0, 1.0).unwrap(),
        }
    }

    /// 평균 0, 표준편차 `sigma`인 잡음 하나를 뽑는다.
    pub fn sample(&mut self, sigma: f64) -> f64 {
        sigma * self.normal.sample(&mut self.rng)
    }
}

/// 평균 제곱근 오차.
pub fn rmse(a: &[f64], b: &[f64]) -> f64 {
    assert_eq!(a.len(), b.len());
    (a.iter().zip(b).map(|(x, y)| (x - y).powi(2)).sum::<f64>() / a.len() as f64).sqrt()
}

/// `plots/<name>` 경로를 돌려준다 (폴더가 없으면 만든다).
pub fn plot_path(name: &str) -> PathBuf {
    let dir = PathBuf::from("plots");
    std::fs::create_dir_all(&dir).expect("plots 폴더를 만들 수 없습니다");
    dir.join(name)
}
