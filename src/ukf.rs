//! 무향 칼만 필터 (Unscented Kalman Filter, UKF).
//!
//! EKF는 비선형 함수를 추정값 한 점에서의 접선으로 바꾼다. 불확실성이 크거나 함수가 많이 휘어 있으면
//! 접선이 함수를 제대로 대표하지 못한다. UKF는 함수를 근사하는 대신 **분포를 점 몇 개로 대표**한다.
//!
//! ```text
//! 1. 평균 x̂와 공분산 P를 대표하는 시그마 점 2N+1개를 고른다
//!      χ₀ = x̂,   χᵢ = x̂ ± (√((N+λ)P))ᵢ
//! 2. 점들을 비선형 함수에 그대로 통과시킨다 (야코비안이 필요 없다)
//! 3. 통과한 점들의 가중 평균과 가중 공분산을 구한다
//! ```
//!
//! 예측에서는 f에, 보정에서는 h에 이 과정을 적용한다. 나머지 구조는 칼만 필터와 같다.

use crate::kalman::KalmanError;
use nalgebra::{SMatrix, SVector};

/// 상태 `N`차원, 측정 `M`차원의 무향 칼만 필터.
#[derive(Debug, Clone)]
pub struct UnscentedKalmanFilter<const N: usize, const M: usize> {
    /// 상태 추정 벡터 x̂
    pub x: SVector<f64, N>,
    /// 추정 오차 공분산 P
    pub p: SMatrix<f64, N, N>,
    /// 프로세스 잡음 공분산 Q
    pub q: SMatrix<f64, N, N>,
    /// 측정 잡음 공분산 R
    pub r: SMatrix<f64, M, M>,
    /// 시그마 점을 평균에서 얼마나 멀리 둘지 (보통 1e-3 ~ 1)
    pub alpha: f64,
    /// 분포의 사전 지식을 반영하는 값 (가우시안이면 2가 최적)
    pub beta: f64,
    /// 보조 스케일 값 (보통 0)
    pub kappa: f64,
}

impl<const N: usize, const M: usize> UnscentedKalmanFilter<N, M> {
    pub fn new(
        x0: SVector<f64, N>,
        p0: SMatrix<f64, N, N>,
        q: SMatrix<f64, N, N>,
        r: SMatrix<f64, M, M>,
    ) -> Self {
        Self {
            x: x0,
            p: p0,
            q,
            r,
            alpha: 1.0,
            beta: 2.0,
            kappa: 0.0,
        }
    }

    fn lambda(&self) -> f64 {
        self.alpha * self.alpha * (N as f64 + self.kappa) - N as f64
    }

    /// 평균용 가중치와 공분산용 가중치 (0번 점, 나머지 점)
    fn weights(&self) -> ((f64, f64), f64) {
        let (n, lambda) = (N as f64, self.lambda());
        let w0_mean = lambda / (n + lambda);
        let w0_cov = w0_mean + 1.0 - self.alpha * self.alpha + self.beta;
        ((w0_mean, w0_cov), 0.5 / (n + lambda))
    }

    /// 현재 x̂, P를 대표하는 시그마 점 2N+1개.
    pub fn sigma_points(&self) -> Result<Vec<SVector<f64, N>>, KalmanError> {
        // 행렬 제곱근: (N+λ)P = L Lᵀ 인 L의 열을 쓴다 (촐레스키 분해)
        let scaled = self.p * (N as f64 + self.lambda());
        let l = scaled
            .cholesky()
            .ok_or(KalmanError::SingularInnovationCovariance)?
            .l();
        let mut points = Vec::with_capacity(2 * N + 1);
        points.push(self.x);
        for i in 0..N {
            let column = l.column(i).into_owned();
            points.push(self.x + column);
            points.push(self.x - column);
        }
        Ok(points)
    }

    /// 예측 단계. `f`는 상태 전이 함수이고, 야코비안은 필요 없다.
    pub fn predict(
        &mut self,
        f: impl Fn(&SVector<f64, N>) -> SVector<f64, N>,
    ) -> Result<(), KalmanError> {
        let ((w0_mean, w0_cov), w) = self.weights();
        let points: Vec<_> = self.sigma_points()?.iter().map(&f).collect();
        let mut x = points[0] * w0_mean;
        for point in &points[1..] {
            x += point * w;
        }
        let mut p = self.q;
        for (i, point) in points.iter().enumerate() {
            let d = point - x;
            p += d * d.transpose() * if i == 0 { w0_cov } else { w };
        }
        self.x = x;
        self.p = p;
        Ok(())
    }

    /// 보정 단계. 잔차를 단순 뺄셈으로 계산한다.
    pub fn update(
        &mut self,
        z: &SVector<f64, M>,
        h: impl Fn(&SVector<f64, N>) -> SVector<f64, M>,
    ) -> Result<(), KalmanError> {
        self.update_with_residual(z, h, |a, b| a - b)
    }

    /// 보정 단계. 측정값에 각도가 있으면 `residual`에서 각도 차이를 (−π, π]로 접는다.
    ///
    /// ```text
    /// Zᵢ = h(χᵢ)
    /// ẑ  = Σ wᵢ Zᵢ                      (예상 측정값)
    /// S  = Σ wᵢ (Zᵢ − ẑ)(Zᵢ − ẑ)ᵀ + R   (잔차 공분산)
    /// C  = Σ wᵢ (χᵢ − x̂)(Zᵢ − ẑ)ᵀ       (상태와 측정의 교차 공분산)
    /// K  = C S⁻¹
    /// x̂ ← x̂ + K (z − ẑ),   P ← P − K S Kᵀ
    /// ```
    pub fn update_with_residual(
        &mut self,
        z: &SVector<f64, M>,
        h: impl Fn(&SVector<f64, N>) -> SVector<f64, M>,
        residual: impl Fn(&SVector<f64, M>, &SVector<f64, M>) -> SVector<f64, M>,
    ) -> Result<(), KalmanError> {
        let ((_, w0_cov), w) = self.weights();
        let points = self.sigma_points()?;
        let measured: Vec<_> = points.iter().map(&h).collect();

        // 각도가 섞여 있어도 평균이 맞도록, 0번 점을 기준으로 한 차이를 평균한다.
        let mut offset = SVector::<f64, M>::zeros();
        for zi in &measured[1..] {
            offset += residual(zi, &measured[0]) * w;
        }
        let z_mean = measured[0] + offset;

        let mut s = self.r;
        let mut cross = SMatrix::<f64, N, M>::zeros();
        for (i, (point, zi)) in points.iter().zip(&measured).enumerate() {
            let weight = if i == 0 { w0_cov } else { w };
            let dz = residual(zi, &z_mean);
            s += dz * dz.transpose() * weight;
            cross += (point - self.x) * dz.transpose() * weight;
        }
        let k = cross
            * s.try_inverse()
                .ok_or(KalmanError::SingularInnovationCovariance)?;
        self.x += k * residual(z, &z_mean);
        self.p -= k * s * k.transpose();
        // 부동소수점 오차로 대칭이 깨지지 않게 한다
        self.p = (self.p + self.p.transpose()) * 0.5;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kalman::KalmanFilter;
    use nalgebra::{Matrix1, Matrix1x2, Matrix2, Vector1, Vector2};

    /// 모델이 선형이면 UKF는 선형 칼만 필터와 같은 결과를 낸다.
    #[test]
    fn linear_model_matches_linear_filter() {
        let f = Matrix2::new(1.0, 0.1, 0.0, 1.0);
        let h = Matrix1x2::new(1.0, 0.0);
        let (q, r) = (Matrix2::identity() * 1e-3, Matrix1::new(0.5));
        let (x0, p0) = (Vector2::new(0.0, 1.0), Matrix2::identity() * 10.0);
        let mut kf = KalmanFilter::<2, 1>::new(x0, p0, f, h, q, r);
        let mut ukf = UnscentedKalmanFilter::<2, 1>::new(x0, p0, q, r);
        for z in [0.2, 0.1, 0.5, 0.3, 0.9, 0.6] {
            let z = Vector1::new(z);
            kf.step(&z).unwrap();
            ukf.predict(|x| f * x).unwrap();
            ukf.update(&z, |x| h * x).unwrap();
            assert!((kf.x - ukf.x).abs().max() < 1e-9);
            assert!((kf.p - ukf.p).abs().max() < 1e-9);
        }
    }

    /// 시그마 점의 가중 평균과 가중 공분산은 원래의 x̂와 P를 그대로 되돌려 준다.
    #[test]
    fn sigma_points_reproduce_mean_and_covariance() {
        let ukf = UnscentedKalmanFilter::<2, 1>::new(
            Vector2::new(3.0, -1.0),
            Matrix2::new(4.0, 1.2, 1.2, 2.0),
            Matrix2::zeros(),
            Matrix1::new(1.0),
        );
        let ((w0_mean, w0_cov), w) = ukf.weights();
        let points = ukf.sigma_points().unwrap();
        assert_eq!(points.len(), 5);
        let mean = points[0] * w0_mean
            + points[1..]
                .iter()
                .fold(Vector2::zeros(), |acc, p| acc + p * w);
        let mut cov = Matrix2::zeros();
        for (i, p) in points.iter().enumerate() {
            cov += (p - mean) * (p - mean).transpose() * if i == 0 { w0_cov } else { w };
        }
        assert!((mean - ukf.x).norm() < 1e-12);
        assert!((cov - ukf.p).abs().max() < 1e-12);
    }

    /// 극좌표를 직교좌표로 바꿀 때, 각도 불확실성이 크면 평균이 원점 쪽으로 당겨진다.
    /// 접선 근사(EKF 방식)는 이 효과를 놓치고, 시그마 점은 잡아낸다.
    #[test]
    fn captures_the_bias_that_linearization_misses() {
        // 상태 [거리, 각도] = [100, 0], 각도 표준편차 0.4 rad. 함수: x = r·cos θ
        let (r0, sigma) = (100.0, 0.4_f64);
        let mut ukf = UnscentedKalmanFilter::<2, 1>::new(
            Vector2::new(r0, 0.0),
            Matrix2::new(1.0, 0.0, 0.0, sigma * sigma),
            Matrix2::zeros(),
            Matrix1::new(1.0),
        );
        // predict에 좌표 변환을 넣어 평균이 어떻게 옮겨지는지만 본다 (두 번째 성분은 그대로 둔다)
        ukf.predict(|s| Vector2::new(s[0] * s[1].cos(), s[1]))
            .unwrap();
        let exact = r0 * (-sigma * sigma / 2.0).exp(); // E[r cos θ] = r·exp(−σ²/2) ≈ 92.3
        let linearized = r0; // 접선 근사는 r·cos(0) = 100 그대로
        assert!(
            (ukf.x[0] - exact).abs() < 0.5,
            "UKF {:.2}, 참값 {exact:.2}",
            ukf.x[0]
        );
        assert!((linearized - exact).abs() > 7.0);
    }
}
