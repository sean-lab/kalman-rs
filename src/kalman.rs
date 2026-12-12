//! 행렬 형태의 선형 칼만 필터.
//!
//! ```text
//! 시스템 모델:  x_k = F x_{k-1} + w,   w ~ N(0, Q)
//! 측정 모델:    z_k = H x_k     + v,   v ~ N(0, R)
//! ```
//!
//! 상태 차원 `N`과 측정 차원 `M`은 const 제네릭이라, 행렬 크기가 맞지 않으면 컴파일이 되지 않는다.

use nalgebra::{SMatrix, SVector};
use std::fmt;

/// 보정 단계에서 생길 수 있는 오류.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KalmanError {
    /// 잔차 공분산 S = H P Hᵀ + R 의 역행렬을 구할 수 없다.
    SingularInnovationCovariance,
}

impl fmt::Display for KalmanError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::SingularInnovationCovariance => {
                write!(
                    f,
                    "잔차 공분산 S의 역행렬을 구할 수 없습니다 (R을 확인하세요)"
                )
            }
        }
    }
}

impl std::error::Error for KalmanError {}

/// 상태 `N`차원, 측정 `M`차원의 선형 칼만 필터.
#[derive(Debug, Clone)]
pub struct KalmanFilter<const N: usize, const M: usize> {
    /// 상태 추정 벡터 x̂
    pub x: SVector<f64, N>,
    /// 추정 오차 공분산 P
    pub p: SMatrix<f64, N, N>,
    /// 상태 전이 행렬 F: 한 스텝 뒤 상태가 어떻게 되는지
    pub f: SMatrix<f64, N, N>,
    /// 측정 행렬 H: 상태에서 측정값이 어떻게 나오는지
    pub h: SMatrix<f64, M, N>,
    /// 프로세스 잡음 공분산 Q
    pub q: SMatrix<f64, N, N>,
    /// 측정 잡음 공분산 R
    pub r: SMatrix<f64, M, M>,
}

impl<const N: usize, const M: usize> KalmanFilter<N, M> {
    pub fn new(
        x0: SVector<f64, N>,
        p0: SMatrix<f64, N, N>,
        f: SMatrix<f64, N, N>,
        h: SMatrix<f64, M, N>,
        q: SMatrix<f64, N, N>,
        r: SMatrix<f64, M, M>,
    ) -> Self {
        Self {
            x: x0,
            p: p0,
            f,
            h,
            q,
            r,
        }
    }

    /// 예측 단계.
    ///
    /// ```text
    /// x̂⁻ = F x̂
    /// P⁻ = F P Fᵀ + Q
    /// ```
    pub fn predict(&mut self) {
        self.x = self.f * self.x;
        self.p = self.f * self.p * self.f.transpose() + self.q;
    }

    /// 제어 입력이 있는 예측 단계.
    ///
    /// 모터에 준 명령이나 히터의 출력처럼 **이미 알고 있는 입력** u가 상태를 바꾼다면,
    /// 그 효과를 잡음 Q에 떠넘기지 않고 예측에 직접 넣는다. `b`는 입력이 상태에 미치는 영향이다.
    ///
    /// ```text
    /// x̂⁻ = F x̂ + B u
    /// P⁻ = F P Fᵀ + Q        (u는 정확히 아는 값이므로 불확실성을 늘리지 않는다)
    /// ```
    pub fn predict_with_control<const C: usize>(
        &mut self,
        b: &SMatrix<f64, N, C>,
        u: &SVector<f64, C>,
    ) {
        self.x = self.f * self.x + b * u;
        self.p = self.f * self.p * self.f.transpose() + self.q;
    }

    /// 상태를 바꾸지 않고 잔차 y = z − H x̂와 잔차 공분산 S = H P Hᵀ + R만 계산한다.
    /// 예측 단계 뒤, 보정 단계 앞에 부르면 필터가 "이 측정값을 얼마나 예상했는가"를 볼 수 있다.
    pub fn innovation(&self, z: &SVector<f64, M>) -> (SVector<f64, M>, SMatrix<f64, M, M>) {
        (
            z - self.h * self.x,
            self.h * self.p * self.h.transpose() + self.r,
        )
    }

    /// 보정 단계. 사용한 칼만 이득 K를 돌려준다.
    ///
    /// ```text
    /// y = z − H x̂⁻            (잔차)
    /// S = H P⁻ Hᵀ + R          (잔차 공분산)
    /// K = P⁻ Hᵀ S⁻¹            (칼만 이득)
    /// x̂ = x̂⁻ + K y
    /// P = (I − K H) P⁻ (I − K H)ᵀ + K R Kᵀ   (Joseph 형태)
    /// ```
    pub fn update(&mut self, z: &SVector<f64, M>) -> Result<SMatrix<f64, N, M>, KalmanError> {
        let y = z - self.h * self.x;
        let s = self.h * self.p * self.h.transpose() + self.r;
        let s_inv = s
            .try_inverse()
            .ok_or(KalmanError::SingularInnovationCovariance)?;
        let k = self.p * self.h.transpose() * s_inv;

        self.x += k * y;

        // P = (I − K H) P 가 교과서 식이지만, 부동소수점 오차가 쌓이면 대칭성과
        // 양의 정부호성이 깨질 수 있다. Joseph 형태는 식이 길지만 수치적으로 안정적이다.
        let i_kh = SMatrix::<f64, N, N>::identity() - k * self.h;
        self.p = i_kh * self.p * i_kh.transpose() + k * self.r * k.transpose();
        Ok(k)
    }

    /// 예측과 보정을 한 번에 수행한다.
    pub fn step(&mut self, z: &SVector<f64, M>) -> Result<(), KalmanError> {
        self.predict();
        self.update(z).map(|_| ())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kalman1d::Kalman1D;
    use nalgebra::{Matrix1, Matrix1x2, Matrix2, Vector1, Vector2};

    #[test]
    fn one_dimensional_case_matches_scalar_filter() {
        let (q, r) = (0.05, 2.0);
        let mut scalar = Kalman1D::new(1.0, 10.0, q, r);
        let mut matrix = KalmanFilter::<1, 1>::new(
            Vector1::new(1.0),
            Matrix1::new(10.0),
            Matrix1::new(1.0),
            Matrix1::new(1.0),
            Matrix1::new(q),
            Matrix1::new(r),
        );
        for z in [0.3, 1.8, -0.4, 2.2, 0.9, 1.1] {
            scalar.step(z);
            matrix.step(&Vector1::new(z)).unwrap();
            assert!((scalar.x - matrix.x[0]).abs() < 1e-12);
            assert!((scalar.p - matrix.p[(0, 0)]).abs() < 1e-12);
        }
    }

    /// 위치만 재도 속도를 알아낸다: 잡음 없는 등속 운동 측정을 넣으면 속도 추정이 참값으로 수렴한다.
    #[test]
    fn recovers_unmeasured_velocity() {
        let dt = 0.1;
        let mut kf = KalmanFilter::<2, 1>::new(
            Vector2::zeros(),
            Matrix2::identity() * 100.0,
            Matrix2::new(1.0, dt, 0.0, 1.0),
            Matrix1x2::new(1.0, 0.0),
            Matrix2::zeros(),
            Matrix1::new(0.01),
        );
        let v_true = 3.0;
        for k in 1..=200 {
            let pos = v_true * dt * k as f64;
            kf.step(&Vector1::new(pos)).unwrap();
        }
        assert!((kf.x[1] - v_true).abs() < 1e-3);
    }

    #[test]
    fn covariance_stays_symmetric() {
        let dt = 0.1;
        let mut kf = KalmanFilter::<2, 1>::new(
            Vector2::zeros(),
            Matrix2::identity() * 1e6,
            Matrix2::new(1.0, dt, 0.0, 1.0),
            Matrix1x2::new(1.0, 0.0),
            Matrix2::identity() * 1e-4,
            Matrix1::new(1.0),
        );
        for k in 0..10_000 {
            kf.step(&Vector1::new((k as f64 * 0.01).sin())).unwrap();
        }
        assert!((kf.p - kf.p.transpose()).abs().max() < 1e-12);
        assert!(kf.p[(0, 0)] > 0.0 && kf.p[(1, 1)] > 0.0);
    }

    /// 아는 입력을 넣으면 측정 없이도 상태를 정확히 따라간다.
    #[test]
    fn control_input_moves_the_prediction() {
        let dt = 0.1;
        let mut kf = KalmanFilter::<2, 1>::new(
            Vector2::zeros(),
            Matrix2::identity() * 1e-6,
            Matrix2::new(1.0, dt, 0.0, 1.0),
            Matrix1x2::new(1.0, 0.0),
            Matrix2::zeros(),
            Matrix1::new(1.0),
        );
        // 가속도 2 m/s²를 1초 동안: 위치 1 m, 속도 2 m/s
        let b = Vector2::new(dt * dt / 2.0, dt);
        for _ in 0..10 {
            kf.predict_with_control(&b, &Vector1::new(2.0));
        }
        assert!((kf.x[0] - 1.0).abs() < 1e-9 && (kf.x[1] - 2.0).abs() < 1e-9);
    }

    #[test]
    fn singular_s_is_reported() {
        let mut kf = KalmanFilter::<1, 1>::new(
            Vector1::zeros(),
            Matrix1::zeros(),
            Matrix1::identity(),
            Matrix1::identity(),
            Matrix1::zeros(),
            Matrix1::zeros(),
        );
        assert_eq!(
            kf.update(&Vector1::new(1.0)),
            Err(KalmanError::SingularInnovationCovariance)
        );
    }
}
