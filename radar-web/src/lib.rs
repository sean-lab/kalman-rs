//! 칼만 레이더의 WebAssembly 진입점.
//!
//! 데스크톱 앱에서는 Rust HTTP 서버가 시뮬레이션을 돌리고 상태를 JSON으로 보낸다.
//! 정적 사이트에는 서버가 없으므로, 같은 시뮬레이션을 브라우저 안에서 돌리고
//! 서버가 보내던 것과 똑같은 JSON 문자열을 돌려준다. 화면 쪽 코드는 그대로 둔다.

use radar_app::filter::Motion;
use radar_app::{intercept, multi, sim};
use wasm_bindgen::prelude::*;

/// 시뮬레이션 틱 [s]
const TICK: f64 = 0.05;
/// 시작할 때 미리 돌려 두는 시간 [s]. 첫 화면부터 트랙이 잡혀 있도록 한다.
const WARMUP: f64 = 120.0;
/// 브라우저 탭이 잠시 멈췄다 돌아와도 한 번에 너무 많이 진행하지 않게 막는 상한 [s]
const MAX_STEP: f64 = 0.5;

/// 지상 레이더 비교 장면 (기계식 vs AESA, 등속 EKF / IMM)
#[wasm_bindgen]
pub struct Comparison {
    world: sim::World,
}

#[wasm_bindgen]
impl Comparison {
    #[wasm_bindgen(constructor)]
    pub fn new(seed: u32) -> Comparison {
        let mut world = sim::World::new(seed as u64);
        for _ in 0..(WARMUP / TICK) as usize {
            world.step(TICK);
        }
        Comparison { world }
    }

    /// 실제로 흐른 시간만큼 진행한다.
    pub fn advance(&mut self, real_dt: f64) {
        self.world.step(real_dt.clamp(0.0, MAX_STEP));
    }

    /// 서버의 `/state?sel=..&filter=..` 응답과 같은 JSON
    pub fn state(&self, sel: u32, imm: bool) -> String {
        let motion = if imm { Motion::Imm } else { Motion::ConstantVelocity };
        self.world.snapshot_json(sel as usize, motion)
    }

    /// 서버의 `/state-classic` 응답과 같은 JSON
    pub fn classic(&self) -> String {
        self.world.classic_json()
    }
}

/// 다가오는 표적 하나를 기계식 레이더와 AESA가 탐지·추적하는 장면
#[wasm_bindgen]
pub struct Intercept {
    scenario: intercept::Scenario,
}

#[wasm_bindgen]
impl Intercept {
    #[wasm_bindgen(constructor)]
    pub fn new(seed: u32) -> Intercept {
        Intercept { scenario: intercept::Scenario::new(seed as u64) }
    }

    pub fn advance(&mut self, real_dt: f64) {
        self.scenario.advance(real_dt.clamp(0.0, MAX_STEP));
    }

    pub fn set_speed(&mut self, speed: f64) {
        self.scenario.speed = speed.clamp(1.0, 32.0);
    }

    pub fn restart(&mut self) {
        self.scenario.restart();
    }

    /// 서버의 `/intercept-state` 응답과 같은 JSON
    pub fn state(&self) -> String {
        self.scenario.snapshot_json()
    }
}

/// 표적 네 대를 기계식 TWS, 기계식 STT, AESA가 추적하는 장면
#[wasm_bindgen]
pub struct Multi {
    scenario: multi::Scenario,
}

#[wasm_bindgen]
impl Multi {
    #[wasm_bindgen(constructor)]
    pub fn new(seed: u32) -> Multi {
        Multi { scenario: multi::Scenario::new(seed as u64) }
    }

    pub fn advance(&mut self, real_dt: f64) {
        self.scenario.advance(real_dt.clamp(0.0, MAX_STEP));
    }

    pub fn set_speed(&mut self, speed: f64) {
        self.scenario.speed = speed.clamp(1.0, 32.0);
    }

    pub fn restart(&mut self) {
        self.scenario.restart();
    }

    /// 서버의 `/multi-state` 응답과 같은 JSON
    pub fn state(&self) -> String {
        self.scenario.snapshot_json()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_scene_produces_json() {
        let mut c = Comparison::new(2026);
        c.advance(0.2);
        assert!(c.state(0, true).starts_with('{'));
        assert!(c.classic().starts_with('{'));

        let mut i = Intercept::new(2026);
        i.set_speed(8.0);
        i.advance(0.2);
        assert!(i.state().starts_with('{'));
        i.restart();

        let mut m = Multi::new(2026);
        m.advance(0.2);
        assert!(m.state().starts_with('{'));
    }

    #[test]
    fn a_stalled_tab_does_not_jump_ahead() {
        // 탭이 10초 멈췄다 돌아와도 0.5초만 진행한다.
        let mut a = Comparison::new(1);
        let mut b = Comparison::new(1);
        a.advance(10.0);
        b.advance(MAX_STEP);
        assert_eq!(a.classic(), b.classic());
    }
}
