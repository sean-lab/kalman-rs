//! 잔차를 보고 프로세스 잡음 Q를 스스로 조정하는 적응형 튜닝.
//!
//! [`crate::consistency`]의 NIS는 "Q와 R이 맞는가"를 알려 준다. 여기서는 한 걸음 더 나아가
//! 그 값으로 Q를 자동으로 고친다. 최근 NIS의 평균이 기댓값(측정 차원 M)보다 크면 필터가 실제 움직임을
//! 과소평가한 것이므로 Q를 키우고, 작으면 줄인다.
//!
//! ```text
//! 비율 = (최근 창의 평균 NIS) / M
//! 배율 ← 배율 × 비율^이득        (하한과 상한 사이로 제한)
//! Q    = Q_기준 × 배율
//! ```
//!
//! 표적이 가끔 기동하는 경우처럼, Q 하나로는 조용한 구간과 급한 구간을 모두 맞출 수 없을 때 쓴다.

use std::collections::VecDeque;

/// NIS 창 평균으로 Q의 배율을 조정한다.
#[derive(Debug, Clone)]
pub struct NisAdaptiveScale {
    /// 측정 차원 M (NIS의 기댓값)
    measurement_dim: f64,
    /// NIS를 평균하는 창 길이 [스텝]
    window: usize,
    /// 한 스텝에 배율을 얼마나 빠르게 움직일지 (0보다 크고 1 이하)
    gain: f64,
    min_scale: f64,
    max_scale: f64,
    recent: VecDeque<f64>,
    sum: f64,
    scale: f64,
}

impl NisAdaptiveScale {
    /// `window`가 짧을수록 빨리 반응하지만 잡음에 흔들린다. `gain`은 보통 0.1~0.5.
    pub fn new(
        measurement_dim: usize,
        window: usize,
        gain: f64,
        min_scale: f64,
        max_scale: f64,
    ) -> Self {
        assert!(window > 0 && gain > 0.0 && min_scale > 0.0 && min_scale <= max_scale);
        Self {
            measurement_dim: measurement_dim as f64,
            window,
            gain,
            min_scale,
            max_scale,
            recent: VecDeque::with_capacity(window),
            sum: 0.0,
            scale: 1.0_f64.clamp(min_scale, max_scale),
        }
    }

    /// 현재 Q 배율.
    pub fn scale(&self) -> f64 {
        self.scale
    }

    /// 최근 창의 평균 NIS. 창이 아직 차지 않았으면 None.
    pub fn mean_nis(&self) -> Option<f64> {
        (self.recent.len() == self.window).then(|| self.sum / self.window as f64)
    }

    /// 이번 스텝의 NIS를 넣고, 다음 예측에 쓸 Q 배율을 돌려준다.
    pub fn observe(&mut self, nis: f64) -> f64 {
        self.recent.push_back(nis);
        self.sum += nis;
        if self.recent.len() > self.window {
            self.sum -= self.recent.pop_front().expect("창이 비어 있지 않다");
        }
        if let Some(mean) = self.mean_nis() {
            let ratio = (mean / self.measurement_dim).max(1e-6);
            self.scale = (self.scale * ratio.powf(self.gain)).clamp(self.min_scale, self.max_scale);
        }
        self.scale
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scale_holds_when_nis_matches_expectation() {
        let mut a = NisAdaptiveScale::new(2, 10, 0.3, 0.01, 100.0);
        for _ in 0..200 {
            a.observe(2.0);
        }
        assert!((a.scale() - 1.0).abs() < 1e-9);
    }

    #[test]
    fn scale_rises_on_large_nis_and_falls_on_small() {
        let mut a = NisAdaptiveScale::new(2, 10, 0.3, 0.01, 100.0);
        for _ in 0..30 {
            a.observe(8.0);
        }
        assert!(a.scale() > 10.0);
        for _ in 0..200 {
            a.observe(0.5);
        }
        assert!(a.scale() < 0.1);
    }

    #[test]
    fn scale_stays_inside_bounds_and_waits_for_a_full_window() {
        let mut a = NisAdaptiveScale::new(1, 20, 0.5, 0.5, 4.0);
        for _ in 0..19 {
            assert_eq!(a.observe(1000.0), 1.0);
        }
        for _ in 0..100 {
            a.observe(1000.0);
        }
        assert_eq!(a.scale(), 4.0);
        for _ in 0..500 {
            a.observe(0.0);
        }
        assert_eq!(a.scale(), 0.5);
    }
}
