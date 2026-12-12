//! RTS(Rauch–Tung–Striebel) 스무더.
//!
//! 칼만 필터는 "지금까지의 측정값"만으로 현재 상태를 추정한다. 기록을 다 모은 뒤 분석하는 경우라면
//! **그 뒤에 들어온 측정값**까지 써서 지나간 시점의 추정을 고칠 수 있다. 이것이 스무딩이다.
//!
//! 기록을 앞으로 한 번, 뒤로 한 번 처리한다.
//!
//! 1. 앞으로: 평소처럼 필터를 돌리면서 매 스텝의 예측값(x̂⁻, P⁻)과 보정값(x̂, P)을 기록한다.
//! 2. 뒤로: 마지막 스텝에서 시작해 거꾸로 가며, 한 스텝 뒤의 스무딩 결과로 현재 스텝을 고친다.
//!
//! ```text
//! C_k   = P_k Fᵀ (P⁻_{k+1})⁻¹                 (스무더 이득)
//! x̂ˢ_k = x̂_k + C_k (x̂ˢ_{k+1} − x̂⁻_{k+1})
//! Pˢ_k  = P_k + C_k (Pˢ_{k+1} − P⁻_{k+1}) C_kᵀ
//! ```

use crate::kalman::{KalmanError, KalmanFilter};
use nalgebra::{SMatrix, SVector};

/// 필터의 한 스텝 결과. 스무더가 거꾸로 계산할 때 쓴다.
#[derive(Debug, Clone)]
pub struct FilterStep<const N: usize> {
    /// 예측 단계 뒤의 상태 x̂⁻
    pub x_pred: SVector<f64, N>,
    /// 예측 단계 뒤의 공분산 P⁻
    pub p_pred: SMatrix<f64, N, N>,
    /// 보정 단계 뒤의 상태 x̂
    pub x: SVector<f64, N>,
    /// 보정 단계 뒤의 공분산 P
    pub p: SMatrix<f64, N, N>,
}

/// 스무딩한 상태와 공분산.
#[derive(Debug, Clone)]
pub struct Smoothed<const N: usize> {
    pub x: SVector<f64, N>,
    pub p: SMatrix<f64, N, N>,
}

/// 필터를 측정값 전체에 돌리면서 스무더에 필요한 기록을 남긴다.
/// `None`인 측정값은 누락으로 보고 예측만 한다.
pub fn filter_and_record<const N: usize, const M: usize>(
    kf: &mut KalmanFilter<N, M>,
    measurements: &[Option<SVector<f64, M>>],
) -> Result<Vec<FilterStep<N>>, KalmanError> {
    let mut steps = Vec::with_capacity(measurements.len());
    for z in measurements {
        kf.predict();
        let (x_pred, p_pred) = (kf.x, kf.p);
        if let Some(z) = z {
            kf.update(z)?;
        }
        steps.push(FilterStep {
            x_pred,
            p_pred,
            x: kf.x,
            p: kf.p,
        });
    }
    Ok(steps)
}

/// 기록을 뒤에서부터 처리해 스무딩한다. `f`는 필터가 쓴 상태 전이 행렬이다.
pub fn rts_smooth<const N: usize>(
    f: &SMatrix<f64, N, N>,
    steps: &[FilterStep<N>],
) -> Result<Vec<Smoothed<N>>, KalmanError> {
    let Some(last) = steps.last() else {
        return Ok(Vec::new());
    };
    // 마지막 스텝은 뒤에 올 측정값이 없으므로 필터 결과가 곧 스무딩 결과다.
    let mut out = vec![
        Smoothed {
            x: last.x,
            p: last.p,
        };
        steps.len()
    ];
    for k in (0..steps.len() - 1).rev() {
        let next = &steps[k + 1];
        let p_pred_inv = next
            .p_pred
            .try_inverse()
            .ok_or(KalmanError::SingularInnovationCovariance)?;
        let c = steps[k].p * f.transpose() * p_pred_inv;
        let x = steps[k].x + c * (out[k + 1].x - next.x_pred);
        let p = steps[k].p + c * (out[k + 1].p - next.p_pred) * c.transpose();
        // 부동소수점 오차로 대칭이 깨지지 않게 한다.
        out[k] = Smoothed {
            x,
            p: (p + p.transpose()) * 0.5,
        };
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Matrix1, Matrix1x2, Matrix2, Vector1, Vector2};

    /// 테스트용 가우시안 잡음 (선형 합동 난수 12개의 합).
    struct Noise(u64);
    impl Noise {
        fn sample(&mut self) -> f64 {
            let mut sum = 0.0;
            for _ in 0..12 {
                self.0 = self
                    .0
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                sum += (self.0 >> 11) as f64 / (1u64 << 53) as f64;
            }
            sum - 6.0
        }
    }

    type Setup = (
        KalmanFilter<2, 1>,
        Vec<Vector2<f64>>,
        Vec<Option<Vector1<f64>>>,
    );

    fn setup() -> Setup {
        let dt: f64 = 0.1;
        let f = Matrix2::new(1.0, dt, 0.0, 1.0);
        let accel = 0.5;
        let q = Matrix2::new(
            dt.powi(4) / 4.0,
            dt.powi(3) / 2.0,
            dt.powi(3) / 2.0,
            dt * dt,
        ) * accel
            * accel;
        let mut noise = Noise(7);
        let mut state = Vector2::new(0.0, 1.0);
        let (mut truth, mut zs) = (Vec::new(), Vec::new());
        for _ in 0..2000 {
            let a = accel * noise.sample();
            state = f * state + Vector2::new(a * dt * dt / 2.0, a * dt);
            truth.push(state);
            zs.push(Some(Vector1::new(state[0] + noise.sample())));
        }
        let kf = KalmanFilter::<2, 1>::new(
            Vector2::zeros(),
            Matrix2::identity() * 10.0,
            f,
            Matrix1x2::new(1.0, 0.0),
            q,
            Matrix1::new(1.0),
        );
        (kf, truth, zs)
    }

    #[test]
    fn last_step_equals_filter_and_uncertainty_never_grows() {
        let (mut kf, _, zs) = setup();
        let f = kf.f;
        let steps = filter_and_record(&mut kf, &zs).unwrap();
        let smoothed = rts_smooth(&f, &steps).unwrap();
        let (a, b) = (steps.last().unwrap(), smoothed.last().unwrap());
        assert_eq!(a.x, b.x);
        assert_eq!(a.p, b.p);
        for (s, m) in steps.iter().zip(&smoothed) {
            assert!(m.p[(0, 0)] <= s.p[(0, 0)] + 1e-12);
            assert!(m.p[(1, 1)] <= s.p[(1, 1)] + 1e-12);
        }
    }

    #[test]
    fn smoothing_reduces_error_and_matches_its_own_covariance() {
        let (mut kf, truth, zs) = setup();
        let f = kf.f;
        let steps = filter_and_record(&mut kf, &zs).unwrap();
        let smoothed = rts_smooth(&f, &steps).unwrap();
        let rms = |est: Vec<f64>, i: usize| {
            (est.iter()
                .zip(&truth)
                .map(|(e, t)| (e - t[i]).powi(2))
                .sum::<f64>()
                / est.len() as f64)
                .sqrt()
        };
        for i in 0..2 {
            let filt = rms(steps.iter().map(|s| s.x[i]).collect(), i);
            let smth = rms(smoothed.iter().map(|s| s.x[i]).collect(), i);
            assert!(smth < 0.85 * filt, "상태 {i}: {smth} vs {filt}");
        }
        // 스무더가 말하는 σ가 실제 오차와 맞는지 (가운데 구간)
        let mid = 1000;
        let sigma = smoothed[mid].p[(0, 0)].sqrt();
        let actual = rms(smoothed.iter().map(|s| s.x[0]).collect(), 0);
        assert!((actual / sigma - 1.0).abs() < 0.15, "{actual} vs {sigma}");
    }

    #[test]
    fn smoother_fills_a_measurement_gap_from_both_sides() {
        let (mut kf, _, mut zs) = setup();
        for z in &mut zs[500..560] {
            *z = None;
        }
        let f = kf.f;
        let steps = filter_and_record(&mut kf, &zs).unwrap();
        let smoothed = rts_smooth(&f, &steps).unwrap();
        // 필터의 불확실성은 공백의 끝에서 가장 크고, 스무더는 공백의 가운데에서 가장 크다.
        let filt_peak = (500..560)
            .max_by(|&a, &b| steps[a].p[(0, 0)].total_cmp(&steps[b].p[(0, 0)]))
            .unwrap();
        let smooth_peak = (500..560)
            .max_by(|&a, &b| smoothed[a].p[(0, 0)].total_cmp(&smoothed[b].p[(0, 0)]))
            .unwrap();
        assert_eq!(filt_peak, 559);
        assert!((520..540).contains(&smooth_peak), "{smooth_peak}");
        assert!(smoothed[smooth_peak].p[(0, 0)] < 0.5 * steps[filt_peak].p[(0, 0)]);
    }
}
