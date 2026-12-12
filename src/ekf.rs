//! 확장 칼만 필터 (Extended Kalman Filter, EKF).
//!
//! 시스템이나 측정이 비선형일 때 쓴다.
//!
//! ```text
//! 시스템 모델:  x_k = f(x_{k-1}) + w,   w ~ N(0, Q)
//! 측정 모델:    z_k = h(x_k)     + v,   v ~ N(0, R)
//! ```
//!
//! 아이디어는 하나다: 추정값 자체는 비선형 함수 f, h로 그대로 계산하고,
//! 공분산을 다룰 때만 현재 추정값 근처에서 함수를 직선으로 근사한다.
//! 그 기울기 행렬이 야코비안이고, 선형 칼만 필터의 F, H 자리에 들어간다.

use crate::kalman::KalmanError;
use nalgebra::{SMatrix, SVector};

/// 상태 `N`차원, 측정 `M`차원의 확장 칼만 필터.
///
/// 모델 함수는 구조체에 저장하지 않고 `predict`/`update` 호출 때 클로저로 받는다.
#[derive(Debug, Clone)]
pub struct ExtendedKalmanFilter<const N: usize, const M: usize> {
    /// 상태 추정 벡터 x̂
    pub x: SVector<f64, N>,
    /// 추정 오차 공분산 P
    pub p: SMatrix<f64, N, N>,
    /// 프로세스 잡음 공분산 Q
    pub q: SMatrix<f64, N, N>,
    /// 측정 잡음 공분산 R
    pub r: SMatrix<f64, M, M>,
}

impl<const N: usize, const M: usize> ExtendedKalmanFilter<N, M> {
    pub fn new(
        x0: SVector<f64, N>,
        p0: SMatrix<f64, N, N>,
        q: SMatrix<f64, N, N>,
        r: SMatrix<f64, M, M>,
    ) -> Self {
        Self { x: x0, p: p0, q, r }
    }

    /// 예측 단계.
    ///
    /// - `f`: 상태 전이 함수 f(x)
    /// - `f_jacobian`: f의 야코비안 ∂f/∂x
    ///
    /// ```text
    /// F  = ∂f/∂x |x̂        (전이 전 추정값에서 계산)
    /// x̂⁻ = f(x̂)
    /// P⁻ = F P Fᵀ + Q
    /// ```
    pub fn predict(
        &mut self,
        f: impl Fn(&SVector<f64, N>) -> SVector<f64, N>,
        f_jacobian: impl Fn(&SVector<f64, N>) -> SMatrix<f64, N, N>,
    ) {
        let f_mat = f_jacobian(&self.x);
        self.x = f(&self.x);
        self.p = f_mat * self.p * f_mat.transpose() + self.q;
    }

    /// 상태를 바꾸지 않고 잔차 y와 잔차 공분산 S만 계산한다.
    ///
    /// yᵀ S⁻¹ y (마할라노비스 거리²)는 "이 측정값이 이 추정과 얼마나 어울리는가"를 나타낸다.
    /// 여러 표적을 추적할 때 측정값을 어느 트랙에 붙일지 정하는 데 쓴다.
    pub fn innovation(
        &self,
        z: &SVector<f64, M>,
        h: impl Fn(&SVector<f64, N>) -> SVector<f64, M>,
        h_jacobian: impl Fn(&SVector<f64, N>) -> SMatrix<f64, M, N>,
        residual: impl Fn(&SVector<f64, M>, &SVector<f64, M>) -> SVector<f64, M>,
    ) -> (SVector<f64, M>, SMatrix<f64, M, M>) {
        let h_mat = h_jacobian(&self.x);
        let y = residual(z, &h(&self.x));
        let s = h_mat * self.p * h_mat.transpose() + self.r;
        (y, s)
    }

    /// 보정 단계. 잔차를 단순 뺄셈 z − h(x̂⁻)으로 계산한다.
    pub fn update(
        &mut self,
        z: &SVector<f64, M>,
        h: impl Fn(&SVector<f64, N>) -> SVector<f64, M>,
        h_jacobian: impl Fn(&SVector<f64, N>) -> SMatrix<f64, M, N>,
    ) -> Result<SMatrix<f64, N, M>, KalmanError> {
        self.update_with_residual(z, h, h_jacobian, |z, z_pred| z - z_pred)
    }

    /// 보정 단계. 잔차 계산을 직접 지정한다.
    ///
    /// 측정값에 각도가 있으면 단순 뺄셈이 틀린다 (179° − (−179°)는 358°가 아니라 −2°).
    /// 그럴 때 `residual`에서 각도 성분을 (−π, π]로 접어 준다.
    ///
    /// ```text
    /// H = ∂h/∂x |x̂⁻
    /// y = residual(z, h(x̂⁻))
    /// S = H P⁻ Hᵀ + R
    /// K = P⁻ Hᵀ S⁻¹
    /// x̂ = x̂⁻ + K y
    /// P = (I − K H) P⁻ (I − K H)ᵀ + K R Kᵀ
    /// ```
    pub fn update_with_residual(
        &mut self,
        z: &SVector<f64, M>,
        h: impl Fn(&SVector<f64, N>) -> SVector<f64, M>,
        h_jacobian: impl Fn(&SVector<f64, N>) -> SMatrix<f64, M, N>,
        residual: impl Fn(&SVector<f64, M>, &SVector<f64, M>) -> SVector<f64, M>,
    ) -> Result<SMatrix<f64, N, M>, KalmanError> {
        let h_mat = h_jacobian(&self.x);
        let y = residual(z, &h(&self.x));
        let s = h_mat * self.p * h_mat.transpose() + self.r;
        let s_inv = s
            .try_inverse()
            .ok_or(KalmanError::SingularInnovationCovariance)?;
        let k = self.p * h_mat.transpose() * s_inv;

        self.x += k * y;

        let i_kh = SMatrix::<f64, N, N>::identity() - k * h_mat;
        self.p = i_kh * self.p * i_kh.transpose() + k * self.r * k.transpose();
        Ok(k)
    }
}

/// 각도를 (−π, π] 범위로 접는다.
pub fn wrap_angle(a: f64) -> f64 {
    use std::f64::consts::{PI, TAU};
    let w = (a + PI).rem_euclid(TAU) - PI;
    if w == -PI { PI } else { w }
}

/// 중앙 차분으로 야코비안을 수치 계산한다.
///
/// 손으로 유도한 야코비안이 맞는지 검증할 때 쓴다. EKF 버그의 대부분은 야코비안 실수다.
pub fn numerical_jacobian<const N: usize, const M: usize>(
    func: impl Fn(&SVector<f64, N>) -> SVector<f64, M>,
    x: &SVector<f64, N>,
    eps: f64,
) -> SMatrix<f64, M, N> {
    let mut jac = SMatrix::<f64, M, N>::zeros();
    for j in 0..N {
        let mut hi = *x;
        let mut lo = *x;
        hi[j] += eps;
        lo[j] -= eps;
        jac.set_column(j, &((func(&hi) - func(&lo)) / (2.0 * eps)));
    }
    jac
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kalman::KalmanFilter;
    use nalgebra::{Matrix1, Matrix1x2, Matrix2, Vector1, Vector2};
    use std::f64::consts::PI;

    /// f, h가 선형이면 EKF는 선형 칼만 필터와 완전히 같다.
    #[test]
    fn linear_model_matches_linear_filter() {
        let f = Matrix2::new(1.0, 0.1, 0.0, 1.0);
        let h = Matrix1x2::new(1.0, 0.0);
        let (q, r) = (Matrix2::identity() * 1e-3, Matrix1::new(0.5));
        let (x0, p0) = (Vector2::new(0.0, 1.0), Matrix2::identity() * 10.0);

        let mut kf = KalmanFilter::<2, 1>::new(x0, p0, f, h, q, r);
        let mut ekf = ExtendedKalmanFilter::<2, 1>::new(x0, p0, q, r);
        for z in [0.2, 0.1, 0.5, 0.3, 0.9, 0.6] {
            let z = Vector1::new(z);
            kf.step(&z).unwrap();
            ekf.predict(|x| f * x, |_| f);
            ekf.update(&z, |x| h * x, |_| h).unwrap();
            assert!((kf.x - ekf.x).abs().max() < 1e-12);
            assert!((kf.p - ekf.p).abs().max() < 1e-12);
        }
    }

    #[test]
    fn wrap_angle_folds_into_range() {
        assert!((wrap_angle(3.0 * PI / 2.0) + PI / 2.0).abs() < 1e-12);
        assert!((wrap_angle(-3.0 * PI / 2.0) - PI / 2.0).abs() < 1e-12);
        assert!((wrap_angle(0.3) - 0.3).abs() < 1e-12);
        assert_eq!(wrap_angle(-PI), PI);
        // 179° − (−179°) = 358° → −2°
        let d = wrap_angle(179f64.to_radians() - (-179f64).to_radians());
        assert!((d - (-2f64).to_radians()).abs() < 1e-12);
    }

    #[test]
    fn numerical_jacobian_matches_analytic() {
        // h(x, y) = [√(x²+y²), atan2(y, x)]
        let h = |s: &Vector2<f64>| Vector2::new(s.norm(), s[1].atan2(s[0]));
        let x = Vector2::new(3.0, 4.0);
        let analytic = Matrix2::new(3.0 / 5.0, 4.0 / 5.0, -4.0 / 25.0, 3.0 / 25.0);
        let numeric = numerical_jacobian(h, &x, 1e-6);
        assert!((analytic - numeric).abs().max() < 1e-8);
    }
}
