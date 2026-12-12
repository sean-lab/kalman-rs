//! 칼만 필터 학습용 크레이트.
//!
//! - [`kalman1d::Kalman1D`]: 스칼라(1차원) 칼만 필터. 수식이 가장 단순해서 원리를 익히기 좋다.
//! - [`kalman::KalmanFilter`]: 행렬 형태의 일반 선형 칼만 필터. 차원은 const 제네릭으로 컴파일 타임에 검사한다.
//! - [`ekf::ExtendedKalmanFilter`]: 비선형 모델을 야코비안으로 선형화하는 확장 칼만 필터.
//! - [`ukf::UnscentedKalmanFilter`]: 야코비안 없이 시그마 점으로 비선형 모델을 다루는 무향 칼만 필터.
//! - [`consistency`]: 잔차(NIS)로 필터의 튜닝이 맞는지 검증하는 도구.
//! - [`adaptive::NisAdaptiveScale`]: NIS를 보고 Q를 스스로 조정하는 적응형 튜닝.
//! - [`smoother`]: 뒤에 들어온 측정값까지 써서 지나간 추정을 고치는 RTS 스무더.
//! - [`imm::Imm`]: 운동 모델 여러 개를 함께 돌리는 IMM 필터. 기동하는 표적에 쓴다.

pub mod adaptive;
pub mod consistency;
pub mod ekf;
pub mod imm;
pub mod kalman;
pub mod kalman1d;
pub mod smoother;
pub mod ukf;

pub use ekf::ExtendedKalmanFilter;
pub use imm::{Imm, ModeStep};
pub use kalman::{KalmanError, KalmanFilter};
pub use kalman1d::Kalman1D;
pub use ukf::UnscentedKalmanFilter;
