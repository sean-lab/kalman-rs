//! IMM (Interacting Multiple Model) 필터.
//!
//! 표적이 어떤 운동을 하는지 모를 때 쓴다. 직선 비행, 좌선회, 우선회처럼 운동 모델을 여러 개 두고
//! 모델마다 필터를 하나씩 돌린 다음, 각 모델이 측정값을 얼마나 잘 설명했는지에 따라
//! "지금 어느 모델이 맞는가"의 확률 μ를 갱신한다. 최종 추정은 μ로 가중 평균한 값이다.
//!
//! 한 스텝은 네 단계다.
//!
//! ```text
//! 1. 섞기      모드가 바뀌었을 가능성을 반영해 각 필터의 출발점을 다른 필터들과 섞는다
//!              c_j     = Σ_i π_ij μ_i                    (예측 모드 확률)
//!              μ_i|j   = π_ij μ_i / c_j
//!              x̂_0j    = Σ_i μ_i|j x̂_i
//!              P_0j    = Σ_i μ_i|j [P_i + (x̂_i − x̂_0j)(x̂_i − x̂_0j)ᵀ]
//! 2. 예측      필터 j를 자기 모델 F_j, Q_j로 예측한다
//! 3. 보정      필터 j를 측정값으로 보정하고, 가능도 Λ_j = N(y_j; 0, S_j)를 구한다
//! 4. 모드 갱신  μ_j ∝ Λ_j c_j
//!              x̂ = Σ_j μ_j x̂_j,   P = Σ_j μ_j [P_j + (x̂_j − x̂)(x̂_j − x̂)ᵀ]
//! ```
//!
//! π_ij는 모드 i에서 j로 바뀔 확률(전이 행렬)이다.

use crate::ekf::ExtendedKalmanFilter;
use crate::kalman::KalmanError;
use nalgebra::{SMatrix, SVector};

/// 한 모드의 한 스텝 동역학: x_k = F x_{k-1} + w,  w ~ N(0, Q).
///
/// 모드별 운동 모델은 선형으로 두었다 (등속, 선회율이 정해진 선회 모두 선형이다).
/// 비선형인 것은 측정 모델이고, 그것은 EKF가 처리한다.
#[derive(Debug, Clone, Copy)]
pub struct ModeStep<const N: usize> {
    pub f: SMatrix<f64, N, N>,
    pub q: SMatrix<f64, N, N>,
}

/// 상태 `N`차원, 측정 `M`차원, 모드 `K`개의 IMM 필터.
#[derive(Debug, Clone)]
pub struct Imm<const N: usize, const M: usize, const K: usize> {
    /// 모드별 필터
    pub filters: [ExtendedKalmanFilter<N, M>; K],
    /// 모드 확률 μ (합은 1)
    pub mu: [f64; K],
}

impl<const N: usize, const M: usize, const K: usize> Imm<N, M, K> {
    /// 모든 모드가 같은 초기 추정에서 출발한다. `mu0`는 초기 모드 확률.
    pub fn new(
        x0: SVector<f64, N>,
        p0: SMatrix<f64, N, N>,
        r: SMatrix<f64, M, M>,
        mu0: [f64; K],
    ) -> Self {
        Self {
            filters: std::array::from_fn(|_| {
                ExtendedKalmanFilter::new(x0, p0, SMatrix::zeros(), r)
            }),
            mu: mu0,
        }
    }

    /// 1~2단계: 섞기와 모드별 예측. `transition[i][j]`는 모드 i에서 j로 바뀔 확률.
    ///
    /// 호출 뒤 `mu`는 예측 모드 확률 c가 된다.
    pub fn predict(&mut self, transition: &[[f64; K]; K], steps: &[ModeStep<N>; K]) {
        let mut c = [0.0; K];
        for (j, c_j) in c.iter_mut().enumerate() {
            *c_j = (0..K).map(|i| transition[i][j] * self.mu[i]).sum();
        }
        let old: [(SVector<f64, N>, SMatrix<f64, N, N>); K] =
            std::array::from_fn(|i| (self.filters[i].x, self.filters[i].p));
        for j in 0..K {
            // 확률이 0인 모드는 섞을 것이 없다.
            if c[j] > 1e-12 {
                let weight = |i: usize| transition[i][j] * self.mu[i] / c[j];
                let mut x0 = SVector::<f64, N>::zeros();
                for (i, (x, _)) in old.iter().enumerate() {
                    x0 += x * weight(i);
                }
                let mut p0 = SMatrix::<f64, N, N>::zeros();
                for (i, (x, p)) in old.iter().enumerate() {
                    let d = x - x0;
                    p0 += (p + d * d.transpose()) * weight(i);
                }
                self.filters[j].x = x0;
                self.filters[j].p = p0;
            }
            let f = steps[j].f;
            self.filters[j].q = steps[j].q;
            self.filters[j].predict(|x| f * x, |_| f);
        }
        self.mu = c;
    }

    /// 3~4단계: 모드별 보정과 모드 확률 갱신.
    pub fn update(
        &mut self,
        z: &SVector<f64, M>,
        h: impl Fn(&SVector<f64, N>) -> SVector<f64, M>,
        h_jacobian: impl Fn(&SVector<f64, N>) -> SMatrix<f64, M, N>,
        residual: impl Fn(&SVector<f64, M>, &SVector<f64, M>) -> SVector<f64, M>,
    ) -> Result<(), KalmanError> {
        // 가능도는 아주 작은 수가 되기 쉬우므로 로그로 다룬다.
        let mut log_likelihood = [0.0; K];
        for (j, log_l) in log_likelihood.iter_mut().enumerate() {
            let (y, s) = self.filters[j].innovation(z, &h, &h_jacobian, &residual);
            let chol = s
                .cholesky()
                .ok_or(KalmanError::SingularInnovationCovariance)?;
            let d2 = y.dot(&chol.solve(&y));
            let log_det: f64 = (0..M).map(|i| chol.l_dirty()[(i, i)].ln()).sum::<f64>() * 2.0;
            *log_l = -0.5 * (d2 + log_det + M as f64 * std::f64::consts::TAU.ln());
            self.filters[j].update_with_residual(z, &h, &h_jacobian, &residual)?;
        }
        let max = log_likelihood
            .iter()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max);
        let mut total = 0.0;
        for (mu, log_l) in self.mu.iter_mut().zip(log_likelihood) {
            *mu *= (log_l - max).exp();
            total += *mu;
        }
        if total > 0.0 {
            self.mu.iter_mut().for_each(|m| *m /= total);
        }
        Ok(())
    }

    /// 모드 확률로 가중 평균한 추정값 x̂와 공분산 P.
    ///
    /// P에는 모드들끼리 추정이 서로 다른 정도(퍼짐)도 더해진다.
    pub fn estimate(&self) -> (SVector<f64, N>, SMatrix<f64, N, N>) {
        let mut x = SVector::<f64, N>::zeros();
        for (filter, mu) in self.filters.iter().zip(self.mu) {
            x += filter.x * mu;
        }
        let mut p = SMatrix::<f64, N, N>::zeros();
        for (filter, mu) in self.filters.iter().zip(self.mu) {
            let d = filter.x - x;
            p += (filter.p + d * d.transpose()) * mu;
        }
        (x, p)
    }

    /// 합친 추정값 기준의 잔차 y와 잔차 공분산 S. 측정값을 트랙에 붙일지 판단할 때 쓴다.
    pub fn innovation(
        &self,
        z: &SVector<f64, M>,
        h: impl Fn(&SVector<f64, N>) -> SVector<f64, M>,
        h_jacobian: impl Fn(&SVector<f64, N>) -> SMatrix<f64, M, N>,
        residual: impl Fn(&SVector<f64, M>, &SVector<f64, M>) -> SVector<f64, M>,
    ) -> (SVector<f64, M>, SMatrix<f64, M, M>) {
        let (x, p) = self.estimate();
        ExtendedKalmanFilter::new(x, p, SMatrix::zeros(), self.filters[0].r)
            .innovation(z, h, h_jacobian, residual)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Matrix2, Matrix2x4, Matrix4, Vector2, Vector4};

    const DT: f64 = 1.0;

    /// 상태 [x, y, vx, vy], 위치를 직접 측정.
    fn h(s: &Vector4<f64>) -> Vector2<f64> {
        Vector2::new(s[0], s[1])
    }
    fn h_jac(_: &Vector4<f64>) -> Matrix2x4<f64> {
        Matrix2x4::new(1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0)
    }
    fn res(z: &Vector2<f64>, zp: &Vector2<f64>) -> Vector2<f64> {
        z - zp
    }
    /// 등속 모델
    fn cv() -> Matrix4<f64> {
        Matrix4::new(
            1.0, 0.0, DT, 0.0, 0.0, 1.0, 0.0, DT, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
        )
    }
    /// 선회율 w [rad/s]가 정해진 선회 모델
    fn turn(w: f64) -> Matrix4<f64> {
        let (s, c) = (w * DT).sin_cos();
        #[rustfmt::skip]
        let f = Matrix4::new(
            1.0, 0.0, s / w,          -(1.0 - c) / w,
            0.0, 1.0, (1.0 - c) / w,  s / w,
            0.0, 0.0, c,              -s,
            0.0, 0.0, s,              c,
        );
        f
    }
    fn q(sigma: f64) -> Matrix4<f64> {
        Matrix4::from_diagonal(&Vector4::new(0.25, 0.25, 1.0, 1.0)) * sigma * sigma
    }

    #[test]
    fn identical_modes_match_single_filter() {
        let (x0, p0, r) = (
            Vector4::new(0.0, 0.0, 10.0, 0.0),
            Matrix4::identity() * 100.0,
            Matrix2::identity() * 4.0,
        );
        let step = ModeStep { f: cv(), q: q(0.5) };
        let mut imm = Imm::<4, 2, 2>::new(x0, p0, r, [0.3, 0.7]);
        let mut single = ExtendedKalmanFilter::<4, 2>::new(x0, p0, step.q, r);
        let transition = [[0.9, 0.1], [0.2, 0.8]];
        for k in 1..=10 {
            let z = Vector2::new(10.0 * k as f64 + 0.3, 0.2 * k as f64);
            imm.predict(&transition, &[step, step]);
            imm.update(&z, h, h_jac, res).unwrap();
            single.predict(|x| step.f * x, |_| step.f);
            single.update(&z, h, h_jac).unwrap();
            let (x, p) = imm.estimate();
            assert!((x - single.x).abs().max() < 1e-9);
            assert!((p - single.p).abs().max() < 1e-9);
            assert!((imm.mu.iter().sum::<f64>() - 1.0).abs() < 1e-12);
        }
    }

    /// 직선 비행 뒤 선회하는 표적: 선회가 시작되면 선회 모드의 확률이 올라가고,
    /// 등속 필터 하나만 쓸 때보다 오차가 작다.
    #[test]
    fn detects_turn_and_beats_single_model() {
        let w = 3.0_f64.to_radians();
        let r = Matrix2::identity() * 25.0;
        let (x0, p0) = (
            Vector4::new(0.0, 0.0, 200.0, 0.0),
            Matrix4::identity() * 100.0,
        );
        let steps = [
            ModeStep { f: cv(), q: q(0.5) },
            ModeStep {
                f: turn(w),
                q: q(1.0),
            },
            ModeStep {
                f: turn(-w),
                q: q(1.0),
            },
        ];
        let transition = [[0.9, 0.05, 0.05], [0.1, 0.9, 0.0], [0.1, 0.0, 0.9]];
        let mut imm = Imm::<4, 2, 3>::new(x0, p0, r, [0.8, 0.1, 0.1]);
        let mut single = ExtendedKalmanFilter::<4, 2>::new(x0, p0, q(0.5), r);

        let mut truth = x0;
        let (mut imm_err, mut single_err) = (0.0, 0.0);
        let mut mu_turn_straight = 0.0;
        let mut mu_turn_turning = 0.0;
        for k in 0..60 {
            let turning = k >= 30;
            truth = if turning {
                turn(w) * truth
            } else {
                cv() * truth
            };
            // 결정적인 "잡음": 크기 약 5 m
            let z = Vector2::new(
                truth[0] + 5.0 * (k as f64 * 1.7).sin(),
                truth[1] + 5.0 * (k as f64 * 2.3).cos(),
            );
            imm.predict(&transition, &steps);
            imm.update(&z, h, h_jac, res).unwrap();
            single.predict(|x| cv() * x, |_| cv());
            single.update(&z, h, h_jac).unwrap();
            if turning && k >= 35 {
                imm_err += (imm.estimate().0 - truth).fixed_rows::<2>(0).norm();
                single_err += (single.x - truth).fixed_rows::<2>(0).norm();
                mu_turn_turning += imm.mu[1] / 25.0;
            } else if (10..30).contains(&k) {
                mu_turn_straight += imm.mu[1] / 20.0;
            }
        }
        assert!(
            mu_turn_straight < 0.2,
            "직선 구간의 선회 확률 {mu_turn_straight:.2}"
        );
        assert!(
            mu_turn_turning > 0.7,
            "선회 구간의 선회 확률 {mu_turn_turning:.2}"
        );
        assert!(
            imm_err < 0.5 * single_err,
            "IMM {imm_err:.0}, 단일 {single_err:.0}"
        );
    }
}
