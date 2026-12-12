//! 3차원 레이더의 운동 모델과 측정 모델 (예제 5와 같은 식).

use nalgebra::{Matrix3x6, Matrix6, Vector3, Vector6};

pub use kalman_rs::ekf::wrap_angle;

/// 등속 모델의 상태 전이 행렬 F(dt). 스캔 간격이 일정하지 않으므로 dt를 인자로 받는다.
pub fn f_mat(dt: f64) -> Matrix6<f64> {
    let mut f = Matrix6::identity();
    for i in 0..3 {
        f[(i, i + 3)] = dt;
    }
    f
}

/// 선회율 `omega` [rad/s]가 정해진 수평 선회 모델의 상태 전이 행렬 (고도 방향은 등속).
/// 속도 벡터가 dt 동안 omega·dt만큼 회전한다. 선회율이 상수이므로 상태에 대해 선형이다.
pub fn f_turn(dt: f64, omega: f64) -> Matrix6<f64> {
    let (sin, cos) = (omega * dt).sin_cos();
    let mut f = f_mat(dt);
    f[(0, 3)] = sin / omega;
    f[(0, 4)] = -(1.0 - cos) / omega;
    f[(1, 3)] = (1.0 - cos) / omega;
    f[(1, 4)] = sin / omega;
    f[(3, 3)] = cos;
    f[(3, 4)] = -sin;
    f[(4, 3)] = sin;
    f[(4, 4)] = cos;
    f
}

/// 무작위 가속도(표준편차 `accel_sigma`)에 대한 프로세스 잡음 Q(dt).
pub fn q_mat(dt: f64, accel_sigma: f64) -> Matrix6<f64> {
    let mut q = Matrix6::zeros();
    for i in 0..3 {
        q[(i, i)] = dt.powi(4) / 4.0;
        q[(i, i + 3)] = dt.powi(3) / 2.0;
        q[(i + 3, i)] = dt.powi(3) / 2.0;
        q[(i + 3, i + 3)] = dt.powi(2);
    }
    q * accel_sigma.powi(2)
}

/// 측정 함수 h(x): 상태 → [거리, 방위각, 고각]
pub fn h(s: &Vector6<f64>) -> Vector3<f64> {
    let (x, y, z) = (s[0], s[1], s[2]);
    let ground = x.hypot(y);
    Vector3::new(ground.hypot(z), y.atan2(x), z.atan2(ground))
}

/// h의 야코비안 (3×6)
pub fn h_jacobian(s: &Vector6<f64>) -> Matrix3x6<f64> {
    let (x, y, z) = (s[0], s[1], s[2]);
    let g2 = (x * x + y * y).max(1e-6);
    let g = g2.sqrt();
    let r2 = g2 + z * z;
    let r = r2.sqrt();
    #[rustfmt::skip]
    let jac = Matrix3x6::new(
         x / r,             y / r,            z / r,  0.0, 0.0, 0.0,
        -y / g2,            x / g2,           0.0,    0.0, 0.0, 0.0,
        -x * z / (r2 * g), -y * z / (r2 * g), g / r2, 0.0, 0.0, 0.0,
    );
    jac
}

/// 잔차: 각도 성분은 (−π, π]로 접는다.
pub fn residual(z: &Vector3<f64>, z_pred: &Vector3<f64>) -> Vector3<f64> {
    Vector3::new(
        z[0] - z_pred[0],
        wrap_angle(z[1] - z_pred[1]),
        wrap_angle(z[2] - z_pred[2]),
    )
}

/// 측정값 [거리, 방위각, 고각] → 직교좌표
pub fn to_cartesian(m: &Vector3<f64>) -> Vector3<f64> {
    let (r, az, el) = (m[0], m[1], m[2]);
    Vector3::new(
        r * el.cos() * az.cos(),
        r * el.cos() * az.sin(),
        r * el.sin(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use kalman_rs::ekf::numerical_jacobian;

    #[test]
    fn jacobian_matches_numerical() {
        let x = Vector6::new(-12_000.0, 21_000.0, 8_000.0, 200.0, -50.0, 5.0);
        let diff = (h_jacobian(&x) - numerical_jacobian(h, &x, 1e-3))
            .abs()
            .max();
        assert!(diff < 1e-8, "{diff}");
    }

    /// 선회 모델을 한 바퀴만큼 적용하면 제자리로 돌아오고, 속력은 변하지 않는다.
    #[test]
    fn turn_model_closes_the_circle() {
        let omega = 3.0_f64.to_radians();
        let x0 = Vector6::new(1_000.0, 2_000.0, 5_000.0, 200.0, 50.0, 0.0);
        let mut x = x0;
        for _ in 0..120 {
            x = f_turn(1.0, omega) * x;
        }
        assert!((x - x0).norm() < 1e-6, "{}", (x - x0).norm());
    }

    #[test]
    fn cartesian_round_trip() {
        let x = Vector6::new(3_000.0, -4_000.0, 1_200.0, 0.0, 0.0, 0.0);
        let p = to_cartesian(&h(&x));
        assert!((p - Vector3::new(3_000.0, -4_000.0, 1_200.0)).norm() < 1e-6);
    }
}
