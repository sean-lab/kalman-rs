//! 칼만 레이더의 시뮬레이션과 추적기.
//!
//! 바이너리(`main.rs`)는 이 모듈들을 HTTP 서버로 내보내고,
//! `radar-web` 크레이트는 같은 모듈을 WebAssembly로 내보내 정적 사이트에서 돌린다.

pub mod filter;
pub mod intercept;
pub mod model;
pub mod multi;
pub mod rng;
pub mod sim;
pub mod tracker;
