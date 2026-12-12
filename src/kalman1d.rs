//! 1차원(스칼라) 칼만 필터.
//!
//! 추정하려는 값 x가 하나뿐이고, 센서가 그 값을 직접 측정한다고 가정한다.
//!
//! ```text
//! 시스템 모델:  x_k = x_{k-1} + w,   w ~ N(0, q)
//! 측정 모델:    z_k = x_k     + v,   v ~ N(0, r)
//! ```

/// 스칼라 칼만 필터.
#[derive(Debug, Clone, Copy)]
pub struct Kalman1D {
    /// 상태 추정값 x̂
    pub x: f64,
    /// 추정 오차 분산 P (추정값을 얼마나 못 믿는지)
    pub p: f64,
    /// 프로세스 잡음 분산 Q (실제 값이 스텝마다 얼마나 흔들리는지)
    pub q: f64,
    /// 측정 잡음 분산 R (센서를 얼마나 못 믿는지)
    pub r: f64,
}

impl Kalman1D {
    /// 초기 추정값 `x0`, 초기 분산 `p0`, 잡음 분산 `q`, `r`로 필터를 만든다.
    pub fn new(x0: f64, p0: f64, q: f64, r: f64) -> Self {
        assert!(
            p0 >= 0.0 && q >= 0.0 && r > 0.0,
            "분산은 음수일 수 없고 r은 0보다 커야 한다"
        );
        Self { x: x0, p: p0, q, r }
    }

    /// 예측 단계: 시간이 한 스텝 흐른다.
    ///
    /// 값은 그대로라고 보지만(x̂⁻ = x̂), 그 사이 불확실성은 Q만큼 늘어난다(P⁻ = P + Q).
    pub fn predict(&mut self) {
        self.p += self.q;
    }

    /// 보정 단계: 측정값 `z`로 추정값을 고친다. 사용한 칼만 이득 K를 돌려준다.
    pub fn update(&mut self, z: f64) -> f64 {
        // 칼만 이득: 전체 불확실성(P + R) 중 내 예측이 차지하는 비율.
        // 0에 가까우면 예측을, 1에 가까우면 측정을 믿는다.
        let k = self.p / (self.p + self.r);
        // 예측과 측정의 차이(잔차)를 K만큼만 반영한다.
        self.x += k * (z - self.x);
        // 측정을 반영했으니 불확실성이 줄어든다.
        self.p *= 1.0 - k;
        k
    }

    /// 예측과 보정을 한 번에 수행하고 새 추정값을 돌려준다.
    pub fn step(&mut self, z: f64) -> f64 {
        self.predict();
        self.update(z);
        self.x
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn first_update_with_huge_p_trusts_measurement() {
        let mut kf = Kalman1D::new(0.0, 1e9, 0.0, 1.0);
        let k = kf.update(5.0);
        assert!(k > 0.999_999);
        assert!((kf.x - 5.0).abs() < 1e-6);
    }

    #[test]
    fn q_zero_equals_running_average() {
        // Q = 0이고 초기 P가 매우 크면 칼만 필터는 단순 누적 평균과 같아진다.
        let zs = [1.0, 2.0, 4.0, 3.0, 5.0];
        // (P를 1e12처럼 극단적으로 키우면 1 − K 계산에서 유효숫자가 사라지므로 1e6 정도만 쓴다.)
        let mut kf = Kalman1D::new(0.0, 1e6, 0.0, 1.0);
        for z in zs {
            kf.step(z);
        }
        let mean = zs.iter().sum::<f64>() / zs.len() as f64;
        assert!((kf.x - mean).abs() < 1e-5);
    }

    #[test]
    fn variance_converges_to_steady_state() {
        // 정상 상태에서 보정 후 분산 P는 P² + qP − qr = 0 의 양의 해로 수렴한다.
        let (q, r) = (0.01, 1.0);
        let mut kf = Kalman1D::new(0.0, 100.0, q, r);
        for _ in 0..1000 {
            kf.step(0.0);
        }
        let expected = (-q + (q * q + 4.0 * q * r).sqrt()) / 2.0;
        assert!((kf.p - expected).abs() < 1e-9);
    }
}
