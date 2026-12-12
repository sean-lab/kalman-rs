//! 트랙 하나가 쓰는 필터. 등속 EKF 하나 또는 IMM(직선 + 좌선회 + 우선회) 중에서 고른다.
//!
//! 추적기는 이 타입의 `predict`/`innovation`/`update`만 쓰므로, 필터 종류를 몰라도 된다.

use crate::model::{f_mat, f_turn, h, h_jacobian, q_mat, residual};
use kalman_rs::{ExtendedKalmanFilter, Imm, ModeStep};
use nalgebra::{Matrix3, Matrix6, Vector3, Vector6};
use std::f64::consts::TAU;

/// 등속 EKF 하나만 쓸 때 가정하는 무작위 가속도 [m/s²].
/// 선회까지 한 모델로 감당해야 해서 크게 잡는다.
const SINGLE_ACCEL_SIGMA: f64 = 6.0;
/// IMM의 직선 모드가 가정하는 무작위 가속도 [m/s²]. 선회는 다른 모드가 맡으므로 작게 잡는다.
const IMM_STRAIGHT_SIGMA: f64 = 2.0;
/// IMM의 선회 모드가 가정하는 무작위 가속도 [m/s²]
const IMM_TURN_SIGMA: f64 = 3.0;
/// IMM의 선회 모드가 가정하는 선회율 [rad/s] (좌 +2.5°/s, 우 −2.5°/s).
/// 실제 선회율(1~3°/s)과 정확히 같지 않아도, 차이는 선회 모드의 프로세스 잡음이 흡수한다.
const IMM_TURN_RATE: f64 = 2.5 * TAU / 360.0;
/// 한 모드에 머무는 평균 시간 [s]. 모드 전이 확률을 정한다.
const IMM_SOJOURN: f64 = 15.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Motion {
    /// 등속 모델 EKF 하나
    ConstantVelocity,
    /// IMM: 직선, 좌선회, 우선회
    Imm,
}

// IMM은 필터 세 개를 담아 크기가 크므로 Box에 넣어 두 변형의 크기를 맞춘다.
#[derive(Debug, Clone)]
#[allow(clippy::large_enum_variant)]
pub enum Filter {
    Single(ExtendedKalmanFilter<6, 3>),
    Imm(Box<Imm<6, 3, 3>>),
}

/// 경과 시간 `dt` 동안의 모드 전이 행렬. 오래 지날수록 모드가 바뀌었을 가능성이 크다.
fn transition(dt: f64) -> [[f64; 3]; 3] {
    let p = 1.0 - (-dt / IMM_SOJOURN).exp();
    // 직선 ↔ 선회만 오간다. 좌선회에서 우선회로 바로 가지는 않는다고 본다.
    [
        [1.0 - p, p / 2.0, p / 2.0],
        [p, 1.0 - p, 0.0],
        [p, 0.0, 1.0 - p],
    ]
}

impl Filter {
    pub fn new(motion: Motion, x0: Vector6<f64>, p0: Matrix6<f64>, r: Matrix3<f64>) -> Self {
        match motion {
            Motion::ConstantVelocity => {
                Self::Single(ExtendedKalmanFilter::new(x0, p0, Matrix6::zeros(), r))
            }
            Motion::Imm => Self::Imm(Box::new(Imm::new(x0, p0, r, [0.8, 0.1, 0.1]))),
        }
    }

    /// 측정 없이 `dt`초 뒤로 예측한다.
    pub fn predict(&mut self, dt: f64) {
        match self {
            Self::Single(ekf) => {
                let f = f_mat(dt);
                ekf.q = q_mat(dt, SINGLE_ACCEL_SIGMA);
                ekf.predict(|x| f * x, |_| f);
            }
            Self::Imm(imm) => {
                let steps = [
                    ModeStep {
                        f: f_mat(dt),
                        q: q_mat(dt, IMM_STRAIGHT_SIGMA),
                    },
                    ModeStep {
                        f: f_turn(dt, IMM_TURN_RATE),
                        q: q_mat(dt, IMM_TURN_SIGMA),
                    },
                    ModeStep {
                        f: f_turn(dt, -IMM_TURN_RATE),
                        q: q_mat(dt, IMM_TURN_SIGMA),
                    },
                ];
                imm.predict(&transition(dt), &steps);
            }
        }
    }

    /// 잔차 y와 잔차 공분산 S (게이트 판정용)
    pub fn innovation(&self, z: &Vector3<f64>) -> (Vector3<f64>, Matrix3<f64>) {
        match self {
            Self::Single(ekf) => ekf.innovation(z, h, h_jacobian, residual),
            Self::Imm(imm) => imm.innovation(z, h, h_jacobian, residual),
        }
    }

    /// 측정값으로 보정한다. 수치 문제로 실패하면 false.
    pub fn update(&mut self, z: &Vector3<f64>) -> bool {
        match self {
            Self::Single(ekf) => ekf.update_with_residual(z, h, h_jacobian, residual).is_ok(),
            Self::Imm(imm) => imm.update(z, h, h_jacobian, residual).is_ok(),
        }
    }

    pub fn state(&self) -> Vector6<f64> {
        match self {
            Self::Single(ekf) => ekf.x,
            Self::Imm(imm) => imm.estimate().0,
        }
    }

    pub fn covariance(&self) -> Matrix6<f64> {
        match self {
            Self::Single(ekf) => ekf.p,
            Self::Imm(imm) => imm.estimate().1,
        }
    }

    /// IMM의 모드 확률 [직선, 좌선회, 우선회]. 등속 EKF면 None.
    pub fn mode_probabilities(&self) -> Option<[f64; 3]> {
        match self {
            Self::Single(_) => None,
            Self::Imm(imm) => Some(imm.mu),
        }
    }
}
