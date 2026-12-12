//! 접근 표적 탐지 장면: 다가오는 Su-35 한 대를 전투기 두 대의 기수 레이더가 각각 탐지하고 추적한다.
//!
//! - 구형 F-16: 기계식 주사 레이더. 안테나가 ±60° 구역을 좌우로 쓸고, 한 프레임에 4초가 걸린다.
//! - F-35: AESA 레이더. 빔을 임의의 순서로 보내 같은 구역을 2초에 스캔하고, 탐지 즉시 확인 빔을 보내며,
//!   트랙에는 추적 빔을 따로 보낸다. 고정 배열이라 정면에서 벗어날수록 이득이 떨어진다 (주사 손실).
//!
//! 두 전투기는 같은 위치에서 같은 표적을 본다고 가정한다 (비교를 위한 설정이다).
//! 좌표는 자기 전투기에 고정된 상대 좌표다: 원점이 자기 전투기, +y가 기수 방향.
//!
//! **모든 성능 수치는 설명용 가정값이다.** 탐지 거리는 공개 자료에 나오는 대략적인 크기
//! (구형 기계식 80 km 안팎, AESA 150 km 이상)와 비슷한 결과가 나오도록 정했을 뿐이고,
//! 실제 장비의 성능이 아니다.
//! 표적의 레이더 반사 면적, 전자전, 지형·기상, 스텔스 효과는 다루지 않는다.

use crate::filter::Motion;
use crate::model::{h, to_cartesian, wrap_angle};
use crate::rng::Rng;
use crate::tracker::{Status, Tracker, TrackerConfig};
use nalgebra::{Matrix3, Vector3, Vector6};
use std::collections::VecDeque;
use std::f64::consts::TAU;
use std::fmt::Write;

pub(crate) const DEG: f64 = TAU / 360.0;

/// 화면에 그리는 최대 거리 [m]
pub(crate) const MAX_RANGE: f64 = 200_000.0;
/// 레이더가 볼 수 있는 방위각 한계 (기수 기준 ±60°)
pub(crate) const AZ_LIMIT: f64 = 60.0 * DEG;
/// 탐색 구역을 몇 줄(고각 단)로 나눠 스캔하는가. 표적은 그중 한 줄에만 걸린다.
pub(crate) const BARS: u32 = 2;
/// AESA 탐색 빔 한 칸의 방위각 폭과 한 줄의 칸 수 (4° × 30칸 = 120°)
pub(crate) const CELL: f64 = 4.0 * DEG;
pub(crate) const CELLS: u32 = 30;
/// 오경보 확률. 탐지 문턱을 정한다.
const PFA: f64 = 1e-6;
/// 측정 잡음
pub(crate) const RANGE_SIGMA: f64 = 100.0;
pub(crate) const ANGLE_SIGMA: f64 = 0.3 * DEG;

/// 자기 전투기 속도 [m/s] (기수 방향)
pub(crate) const OWN_SPEED: f64 = 250.0;
/// 표적 속도 [m/s]와 시작 거리 [m]
pub(crate) const TARGET_SPEED: f64 = 270.0;
const START_RANGE: f64 = 195_000.0;
/// 표적이 이 거리 안으로 들어오면 한 회를 끝낸다 [m]
const END_RANGE: f64 = 20_000.0;

// ── AESA 추적 빔 (sim.rs와 같은 규칙) ──
pub(crate) const TRACK_BEAM_HALF_WIDTH: f64 = 1.0 * DEG;
pub(crate) const TRACK_DWELL: f64 = 0.01;
pub(crate) const CONFIRM_LOOK_INTERVAL: f64 = 0.3;
pub(crate) const MIN_REVISIT: f64 = 0.4;
pub(crate) const MAX_REVISIT: f64 = 2.0;
pub(crate) const REVISIT_SIGMA_GROWTH: f64 = 1.3;
/// 확인·추적 빔은 탐색 빔보다 오래 비춘다. 그만큼 신호 대 잡음비가 커진다 (4배 = 6 dB).
pub(crate) const TRACK_SNR_GAIN: f64 = 4.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorKind {
    Mechanical,
    Aesa,
}

/// 레이더 한 대의 가정값
pub(crate) struct SensorSpec {
    /// 탐색 빔 한 번으로 탐지할 확률이 50%가 되는 거리 [m]
    pub(crate) r50: f64,
    /// 탐색 빔이 방위각을 스캔하는 속도 [rad/s]
    pub(crate) scan_rate: f64,
}

impl SensorKind {
    pub(crate) fn spec(self) -> SensorSpec {
        match self {
            // 프레임 시간 = 구역 폭 120° × 2줄 ÷ 주사 속도
            SensorKind::Mechanical => SensorSpec {
                r50: 55_000.0,
                scan_rate: 60.0 * DEG,
            }, // 4초
            SensorKind::Aesa => SensorSpec {
                r50: 105_000.0,
                scan_rate: 120.0 * DEG,
            }, // 2초
        }
    }
}

/// 주사 손실: 고정 배열(AESA)은 빔을 정면에서 θ만큼 돌리면 유효 면적이 줄어 이득이 떨어진다.
/// 송신과 수신에 각각 cos^1.5(θ)를 적용해 신호 대 잡음비에 cos³(θ)를 곱한다 (흔히 쓰는 근사).
/// 기계식 안테나는 안테나 자체가 표적을 향하므로 손실이 없다.
pub fn scan_loss(kind: SensorKind, az: f64) -> f64 {
    match kind {
        SensorKind::Mechanical => 1.0,
        SensorKind::Aesa => az.cos().max(0.0).powi(3),
    }
}

/// 한 번 비췄을 때의 탐지 확률 (Swerling 1 표적): Pd = Pfa^(1 / (1 + SNR)).
/// SNR은 거리의 네제곱에 반비례한다 (레이더 방정식).
pub fn detection_probability(range: f64, r50: f64, snr_gain: f64) -> f64 {
    // Pd = 0.5가 되는 SNR
    let snr50 = PFA.ln() / 0.5f64.ln() - 1.0;
    let snr = snr_gain * snr50 * (r50 / range).powi(4);
    PFA.powf(1.0 / (1.0 + snr))
}

struct Target {
    /// 상대 위치 [m]
    pos: Vector3<f64>,
    /// 지면 기준 속도 [m/s]
    vel: Vector3<f64>,
    turn_rate: f64,
    next_turn: f64,
}

struct Detection {
    pos: Vector3<f64>,
    t: f64,
}

struct Beam {
    aim: Vector3<f64>,
    t: f64,
    hit: bool,
}

/// 기록할 사건: 발생 시각과 그때의 표적 거리
#[derive(Clone, Copy)]
struct Mark {
    t: f64,
    range: f64,
}

struct Sensor {
    kind: SensorKind,
    tracker: Tracker,
    /// 탐색 빔의 방위각 (기수 기준, 오른쪽이 +) [rad]
    beam_az: f64,
    /// 빔이 움직이는 방향 (+1 오른쪽, −1 왼쪽)
    direction: f64,
    /// 지금 스캔하는 줄 번호. 0번 줄일 때만 표적 고도가 걸린다.
    bar: u32,
    /// AESA 탐색: 이번 프레임에 빔을 보낼 칸의 순서, 지금 몇 번째인지, 다음 빔까지 쌓인 시간
    order: Vec<u32>,
    dwell_index: usize,
    search_clock: f64,
    load: f64,
    detections: VecDeque<Detection>,
    beams: VecDeque<Beam>,
    rng: Rng,
    first_detection: Option<Mark>,
    confirmed: Option<Mark>,
    /// 탐색 빔이 표적을 지나간 횟수와 그중 탐지한 횟수
    passes: u32,
    hits: u32,
    updates: u32,
}

impl Sensor {
    fn new(kind: SensorKind, seed: u64) -> Self {
        let frame = 2.0 * AZ_LIMIT * BARS as f64 / kind.spec().scan_rate;
        let r = Matrix3::from_diagonal(&Vector3::new(
            RANGE_SIGMA.powi(2),
            ANGLE_SIGMA.powi(2),
            ANGLE_SIGMA.powi(2),
        ));
        let cfg = match kind {
            SensorKind::Mechanical => TrackerConfig {
                r,
                motion: Motion::ConstantVelocity,
                min_interval: 0.5 * frame,
                tentative_timeout: 2.5 * frame,
                confirmed_timeout: 4.5 * frame,
                init_speed_sigma: 400.0,
            },
            SensorKind::Aesa => TrackerConfig {
                r,
                motion: Motion::ConstantVelocity,
                min_interval: 0.5 * MIN_REVISIT,
                tentative_timeout: 1.5,
                confirmed_timeout: 6.0,
                init_speed_sigma: 400.0,
            },
        };
        Self {
            kind,
            tracker: Tracker::new(cfg),
            beam_az: -AZ_LIMIT,
            direction: 1.0,
            bar: 0,
            order: (0..CELLS * BARS).collect(),
            dwell_index: 0,
            search_clock: 0.0,
            load: 0.0,
            detections: VecDeque::new(),
            beams: VecDeque::new(),
            rng: Rng::new(seed),
            first_detection: None,
            confirmed: None,
            passes: 0,
            hits: 0,
            updates: 0,
        }
    }

    fn measure(&mut self, truth: &Vector3<f64>, t: f64) -> Vector3<f64> {
        let ideal = h(&Vector6::new(truth[0], truth[1], truth[2], 0.0, 0.0, 0.0));
        let z = Vector3::new(
            ideal[0] + self.rng.gauss(RANGE_SIGMA),
            wrap_angle(ideal[1] + self.rng.gauss(ANGLE_SIGMA)),
            ideal[2] + self.rng.gauss(ANGLE_SIGMA),
        );
        self.detections.push_back(Detection {
            pos: to_cartesian(&z),
            t,
        });
        if self.first_detection.is_none() {
            self.first_detection = Some(Mark {
                t,
                range: truth.norm(),
            });
        }
        z
    }

    fn step(&mut self, target: &Target, t: f64, dt: f64) {
        let spec = self.kind.spec();
        let truth = target.pos;
        let range = truth.norm();
        // 기수 기준 방위각: +y가 정면, 오른쪽이 +
        let target_az = truth[0].atan2(truth[1]);

        // 이번 틱에 탐색 빔이 표적 방향을 비췄는가
        let mut illuminated = false;
        match self.kind {
            SensorKind::Mechanical => {
                // 안테나를 한 틱만큼 돌린다. 구역 끝에 닿으면 방향을 바꾸고 다음 줄로 넘어간다.
                let prev = self.beam_az;
                let mut next = prev + self.direction * spec.scan_rate * dt;
                illuminated =
                    self.bar == 0 && (prev.min(next)..prev.max(next)).contains(&target_az);
                if next.abs() >= AZ_LIMIT {
                    next = AZ_LIMIT * next.signum();
                    self.direction = -self.direction;
                    self.bar = (self.bar + 1) % BARS;
                }
                self.beam_az = next;
            }
            SensorKind::Aesa => {
                // 추적 빔을 먼저 보내고, 남은 시간에 탐색 빔을 보낸다.
                let looks = self.track_looks(&truth, spec.r50, t);
                let used = (looks as f64 * TRACK_DWELL / dt).min(0.9);
                self.load += (used - self.load) * (dt / 2.0).min(1.0);
                self.search_clock += dt * (1.0 - used);
                // 탐색 빔 하나가 한 칸을 비추는 시간. 빔에는 관성이 없으므로 칸을 임의의 순서로 방문한다.
                let dwell = 2.0 * AZ_LIMIT * BARS as f64 / spec.scan_rate / (CELLS * BARS) as f64;
                while self.search_clock >= dwell {
                    self.search_clock -= dwell;
                    if self.dwell_index == 0 {
                        // 새 프레임: 방문 순서를 다시 섞는다 (Fisher-Yates)
                        for i in (1..self.order.len()).rev() {
                            let j = (self.rng.uniform() * (i + 1) as f64) as usize;
                            self.order.swap(i, j.min(i));
                        }
                    }
                    let slot = self.order[self.dwell_index];
                    self.dwell_index = (self.dwell_index + 1) % self.order.len();
                    self.bar = slot / CELLS;
                    let left = -AZ_LIMIT + (slot % CELLS) as f64 * CELL;
                    self.beam_az = left + CELL / 2.0;
                    illuminated |= self.bar == 0 && (left..left + CELL).contains(&target_az);
                }
            }
        }

        if illuminated && target_az.abs() < AZ_LIMIT {
            self.passes += 1;
            if self.rng.uniform()
                < detection_probability(range, spec.r50, scan_loss(self.kind, target_az))
            {
                self.hits += 1;
                let z = self.measure(&truth, t);
                self.tracker.process(&z, t);
            }
        }

        self.tracker.prune(t, MAX_RANGE * 1.2);
        self.updates = self
            .tracker
            .tracks
            .iter()
            .map(|k| k.hits)
            .max()
            .unwrap_or(self.updates)
            .max(self.updates);
        if self.confirmed.is_none()
            && self
                .tracker
                .tracks
                .iter()
                .any(|k| k.status == Status::Confirmed)
        {
            self.confirmed = Some(Mark { t, range });
        }
        while self.detections.front().is_some_and(|d| t - d.t > 10.0) {
            self.detections.pop_front();
        }
        while self.beams.front().is_some_and(|b| t - b.t > 0.6) {
            self.beams.pop_front();
        }
    }

    /// AESA 확인·추적 빔. 필터가 예측한 위치로 빔을 보내고, 다시 볼 시점은 필터의 불확실성으로 정한다.
    fn track_looks(&mut self, truth: &Vector3<f64>, r50: f64, t: f64) -> usize {
        let mut looks = 0;
        for i in 0..self.tracker.tracks.len() {
            let track = &self.tracker.tracks[i];
            let since_look = t - track.last_look;
            let due = match track.status {
                Status::Tentative => since_look >= CONFIRM_LOOK_INTERVAL,
                Status::Confirmed => {
                    since_look >= MIN_REVISIT
                        && (since_look >= MAX_REVISIT
                            || track.sigma_at(t)
                                > REVISIT_SIGMA_GROWTH * track.sigma_at(track.last_update))
                }
            };
            if !due {
                continue;
            }
            let aim = track.position_at(t);
            let angle = (truth.dot(&aim) / (truth.norm() * aim.norm()))
                .clamp(-1.0, 1.0)
                .acos();
            let in_beam =
                angle < TRACK_BEAM_HALF_WIDTH && (truth.norm() - aim.norm()).abs() < 3_000.0;
            let mut hit = false;
            if in_beam
                && self.rng.uniform()
                    < detection_probability(
                        truth.norm(),
                        r50,
                        TRACK_SNR_GAIN * scan_loss(self.kind, truth[0].atan2(truth[1])),
                    )
            {
                let z = self.measure(truth, t);
                hit = self.tracker.update_track(i, &z, t);
            }
            self.tracker.tracks[i].last_look = t;
            self.beams.push_back(Beam { aim, t, hit });
            looks += 1;
        }
        looks
    }

    fn json(&self, target: &Target, t: f64) -> String {
        let spec = self.kind.spec();
        let mark = |m: &Option<Mark>| {
            m.map_or("null".to_string(), |m| {
                format!("{{\"t\":{:.1},\"range\":{:.0}}}", m.t, m.range)
            })
        };
        let dets: Vec<String> = self
            .detections
            .iter()
            .map(|d| {
                format!(
                    "[{:.0},{:.0},{:.0},{:.2}]",
                    d.pos[0],
                    d.pos[1],
                    d.pos[2],
                    t - d.t
                )
            })
            .collect();
        let beams: Vec<String> = self
            .beams
            .iter()
            .map(|b| {
                format!(
                    "[{:.0},{:.0},{:.0},{:.2},{}]",
                    b.aim[0],
                    b.aim[1],
                    b.aim[2],
                    t - b.t,
                    b.hit as u8
                )
            })
            .collect();
        let tracks: Vec<String> = self
            .tracker
            .tracks
            .iter()
            .map(|k| {
                let x = k.state_at(t);
                let hist: Vec<String> =
                    k.history.iter().map(|p| format!("[{:.0},{:.0}]", p[0], p[1])).collect();
                format!(
                    "{{\"id\":{},\"confirmed\":{},\"age\":{:.2},\"sigma\":{:.0},\"p\":[{:.0},{:.0},{:.0}],\"v\":[{:.1},{:.1},{:.1}],\"hist\":[{}]}}",
                    k.id,
                    k.status == Status::Confirmed,
                    t - k.last_update,
                    k.sigma_at(t),
                    x[0],
                    x[1],
                    x[2],
                    x[3],
                    x[4],
                    x[5],
                    hist.join(",")
                )
            })
            .collect();
        // 채점: 확정 트랙과 참값의 거리
        let err = self
            .tracker
            .tracks
            .iter()
            .filter(|k| k.status == Status::Confirmed)
            .map(|k| (k.position_at(t) - target.pos).norm())
            .fold(f64::INFINITY, f64::min);
        let mut s = String::new();
        let _ = write!(
            s,
            "{{\"kind\":\"{}\",\"r50\":{},\"frame\":{:.1},\"beamAz\":{:.4},\"bar\":{},\"load\":{:.1},\
             \"pdNow\":{:.3},\"first\":{},\"confirm\":{},\"passes\":{},\"hits\":{},\"updates\":{},\"err\":{},\
             \"detections\":[{}],\"beams\":[{}],\"tracks\":[{}]}}",
            if self.kind == SensorKind::Aesa {
                "aesa"
            } else {
                "mech"
            },
            spec.r50,
            2.0 * AZ_LIMIT * BARS as f64 / spec.scan_rate,
            self.beam_az,
            self.bar,
            100.0 * self.load,
            detection_probability(
                target.pos.norm(),
                spec.r50,
                scan_loss(self.kind, target.pos[0].atan2(target.pos[1]))
            ),
            mark(&self.first_detection),
            mark(&self.confirmed),
            self.passes,
            self.hits,
            self.updates,
            if err.is_finite() {
                format!("{err:.0}")
            } else {
                "null".to_string()
            },
            dets.join(","),
            beams.join(","),
            tracks.join(",")
        );
        s
    }
}

/// 한 회의 결과: 레이더별 첫 탐지 거리와 트랙 확정 거리 [m]
#[derive(Clone, Copy)]
pub struct Outcome {
    pub first: [Option<f64>; 2],
    pub confirm: [Option<f64>; 2],
}

pub struct Scenario {
    pub t: f64,
    pub run: u32,
    /// 시간 배속
    pub speed: f64,
    seed: u64,
    target: Target,
    sensors: [Sensor; 2],
    rng: Rng,
    /// 끝난 뒤 다음 회를 시작하기까지 남은 실제 시간 [s]
    pause: f64,
    /// 지금까지 끝난 회의 결과
    pub outcomes: Vec<Outcome>,
    /// AESA 레이더가 탐색을 시작하는 표적 거리 [m]. 이보다 멀면 AESA는 꺼져 있다.
    /// 기본값은 무한대(처음부터 켜짐)이고, 시네마틱 기록에서만 "나중에 합류"를 표현하려고 줄인다.
    pub aesa_from_range: f64,
}

impl Scenario {
    pub fn new(seed: u64) -> Self {
        let mut rng = Rng::new(seed);
        let target = Self::spawn(&mut rng);
        Self {
            t: 0.0,
            run: 1,
            speed: 8.0,
            seed,
            target,
            sensors: [
                Sensor::new(SensorKind::Mechanical, seed.wrapping_add(11)),
                Sensor::new(SensorKind::Aesa, seed.wrapping_add(22)),
            ],
            rng,
            pause: 0.0,
            outcomes: Vec::new(),
            aesa_from_range: f64::INFINITY,
        }
    }

    /// 기수 정면 ±25° 안, 195 km 거리에서 이쪽을 향해 날아오는 표적을 만든다.
    fn spawn(rng: &mut Rng) -> Target {
        let az = rng.range(-25.0, 25.0) * DEG;
        let pos = Vector3::new(START_RANGE * az.sin(), START_RANGE * az.cos(), 1_000.0);
        // 상대 위치가 원점으로 향하도록, 지면 기준으로는 자기 전투기의 미래 위치 쪽을 향한다.
        let heading = (-pos[1]).atan2(-pos[0]) + rng.range(-4.0, 4.0) * DEG;
        Target {
            pos,
            vel: Vector3::new(
                TARGET_SPEED * heading.cos(),
                TARGET_SPEED * heading.sin(),
                0.0,
            ),
            turn_rate: 0.0,
            next_turn: rng.range(20.0, 50.0),
        }
    }

    pub fn restart(&mut self) {
        self.run += 1;
        self.t = 0.0;
        self.pause = 0.0;
        self.target = Self::spawn(&mut self.rng);
        let seed = self.seed.wrapping_add(1000 * self.run as u64);
        self.sensors = [
            Sensor::new(SensorKind::Mechanical, seed.wrapping_add(11)),
            Sensor::new(SensorKind::Aesa, seed.wrapping_add(22)),
        ];
    }

    pub fn finished(&self) -> bool {
        self.pause > 0.0
    }

    /// 실제 시간 `real_dt`초만큼 진행한다 (배속 적용).
    pub fn advance(&mut self, real_dt: f64) {
        if self.finished() {
            self.pause -= real_dt;
            if self.pause <= 0.0 {
                self.restart();
            }
            return;
        }
        let mut remaining = real_dt * self.speed;
        while remaining > 1e-9 && !self.finished() {
            let dt = remaining.min(0.05);
            remaining -= dt;
            self.step(dt);
        }
    }

    pub fn step(&mut self, dt: f64) {
        self.t += dt;
        let t = self.t;
        // 표적은 가끔 완만하게 좌우로 방향을 튼다 (최대 1.5°/s).
        if t >= self.target.next_turn {
            let options = [-1.5, 0.0, 0.0, 1.5];
            self.target.turn_rate = options[(self.rng.uniform() * 4.0) as usize % 4] * DEG;
            self.target.next_turn = t + self.rng.range(8.0, 20.0);
        }
        // 정면에서 너무 벗어나면 다시 이쪽으로 돌린다.
        let to_origin = (-self.target.pos[1]).atan2(-self.target.pos[0]);
        let heading = self.target.vel[1].atan2(self.target.vel[0]);
        let off = wrap_angle(to_origin - heading);
        if off.abs() > 12.0 * DEG {
            self.target.turn_rate = 1.5 * DEG * off.signum();
        }
        let (sin, cos) = (self.target.turn_rate * dt).sin_cos();
        let (vx, vy) = (self.target.vel[0], self.target.vel[1]);
        self.target.vel[0] = vx * cos - vy * sin;
        self.target.vel[1] = vx * sin + vy * cos;
        // 상대 위치 = 표적 속도 − 자기 속도
        self.target.pos += (self.target.vel - Vector3::new(0.0, OWN_SPEED, 0.0)) * dt;

        let range = self.target.pos.norm();
        for (i, sensor) in self.sensors.iter_mut().enumerate() {
            if i == 1 && range > self.aesa_from_range {
                continue;
            }
            sensor.step(&self.target, t, dt);
        }

        if self.target.pos.norm() < END_RANGE || t > 900.0 {
            self.outcomes.push(Outcome {
                first: [0, 1].map(|i| self.sensors[i].first_detection.map(|m| m.range)),
                confirm: [0, 1].map(|i| self.sensors[i].confirmed.map(|m| m.range)),
            });
            self.pause = 4.0;
        }
    }

    /// 끝난 회들의 평균 (첫 탐지 거리, 확정 거리) [m]. 한 번도 못 잡은 회는 0으로 센다.
    pub fn averages(&self, sensor: usize) -> (f64, f64) {
        let n = self.outcomes.len().max(1) as f64;
        let first: f64 = self
            .outcomes
            .iter()
            .map(|o| o.first[sensor].unwrap_or(0.0))
            .sum();
        let confirm: f64 = self
            .outcomes
            .iter()
            .map(|o| o.confirm[sensor].unwrap_or(0.0))
            .sum();
        (first / n, confirm / n)
    }

    pub fn snapshot_json(&self) -> String {
        let g = &self.target;
        let rel = g.vel - Vector3::new(0.0, OWN_SPEED, 0.0);
        let sensors: Vec<String> = self.sensors.iter().map(|s| s.json(g, self.t)).collect();
        let avg: Vec<String> = (0..2)
            .map(|i| {
                let (first, confirm) = self.averages(i);
                format!("{{\"first\":{first:.0},\"confirm\":{confirm:.0}}}")
            })
            .collect();
        format!(
            "{{\"t\":{:.2},\"run\":{},\"speed\":{},\"finished\":{},\"maxRange\":{MAX_RANGE},\"azLimit\":{AZ_LIMIT:.4},\
             \"pfa\":{PFA:e},\"trackGain\":{TRACK_SNR_GAIN},\
             \"target\":{{\"p\":[{:.0},{:.0},{:.0}],\"v\":[{:.1},{:.1},{:.1}],\"heading\":{:.4},\"range\":{:.0},\"closing\":{:.0},\"turn\":{:.2}}},\
             \"sensors\":[{}],\"runs\":{},\"avg\":[{}]}}",
            self.t,
            self.run,
            self.speed,
            self.finished(),
            g.pos[0],
            g.pos[1],
            g.pos[2],
            rel[0],
            rel[1],
            rel[2],
            g.vel[1].atan2(g.vel[0]),
            g.pos.norm(),
            -rel.dot(&g.pos) / g.pos.norm(),
            g.turn_rate / DEG,
            sensors.join(","),
            self.outcomes.len(),
            avg.join(",")
        )
    }
}

/// 시네마틱 화면용 기록: 한 회를 처음부터 끝까지 돌리며 틱(0.05초)마다 상태를 적은 JSON.
///
/// 화면은 이 기록을 재생할 뿐이고, 탐지 시점과 트랙은 모두 시뮬레이션과 추적기가 만든 값이다.
///
/// `aesa_from_range`를 주면 AESA 레이더는 표적이 그 거리 안으로 들어온 뒤에야 탐색을 시작한다
/// (F-35가 나중에 합류하는 장면). 기계식 레이더의 기록은 이 값과 상관없이 같다.
pub fn timeline_json(seed: u64, aesa_from_range: Option<f64>) -> String {
    const DT: f64 = 0.05;
    let mut scenario = Scenario::new(seed);
    scenario.aesa_from_range = aesa_from_range.unwrap_or(f64::INFINITY);
    let mut join: Option<Mark> = None;
    let mut passes: Vec<String> = Vec::new();
    let mut seen_passes = 0;
    let mut ticks: Vec<String> = Vec::new();
    let mut detections: [Vec<String>; 2] = [Vec::new(), Vec::new()];
    let mut beams: [Vec<String>; 2] = [Vec::new(), Vec::new()];
    while !scenario.finished() {
        scenario.step(DT);
        let (t, g) = (scenario.t, &scenario.target);
        if join.is_none() && g.pos.norm() <= scenario.aesa_from_range {
            join = Some(Mark { t, range: g.pos.norm() });
        }
        // 기계식 탐색 빔이 표적을 지나간 시각 (탐지 여부와 상관없이)
        if scenario.sensors[0].passes > seen_passes {
            seen_passes = scenario.sensors[0].passes;
            passes.push(format!("{t:.2}"));
        }
        let mut tick = format!(
            "[{:.0},{:.0},{:.4}",
            g.pos[0],
            g.pos[1],
            g.vel[1].atan2(g.vel[0])
        );
        for (i, sensor) in scenario.sensors.iter().enumerate() {
            // 화면에 보일 트랙 하나: 확정 트랙이 있으면 그것, 없으면 임시 트랙
            let best = sensor
                .tracker
                .tracks
                .iter()
                .max_by_key(|k| (k.status == Status::Confirmed, k.hits));
            let track = best.map_or("null".to_string(), |k| {
                let p = k.position_at(t);
                format!(
                    "[{:.0},{:.0},{:.0},{}]",
                    p[0],
                    p[1],
                    k.sigma_at(t),
                    (k.status == Status::Confirmed) as u8
                )
            });
            let _ = write!(tick, ",{:.4},{track}", sensor.beam_az);
            for d in sensor.detections.iter().filter(|d| d.t == t) {
                detections[i].push(format!("[{t:.2},{:.0},{:.0}]", d.pos[0], d.pos[1]));
            }
            for b in sensor.beams.iter().filter(|b| b.t == t) {
                beams[i].push(format!(
                    "[{t:.2},{:.0},{:.0},{}]",
                    b.aim[0], b.aim[1], b.hit as u8
                ));
            }
        }
        tick.push(']');
        ticks.push(tick);
    }
    let mark = |m: &Option<Mark>| {
        m.map_or("null".to_string(), |m| {
            format!("{{\"t\":{:.2},\"range\":{:.0}}}", m.t, m.range)
        })
    };
    let marks: Vec<String> = scenario
        .sensors
        .iter()
        .map(|s| {
            format!(
                "{{\"first\":{},\"confirm\":{}}}",
                mark(&s.first_detection),
                mark(&s.confirmed)
            )
        })
        .collect();
    format!(
        "{{\"dt\":{DT},\"seed\":{seed},\"ownSpeed\":{OWN_SPEED},\"azLimit\":{AZ_LIMIT:.4},\"r50\":[{},{}],\"join\":{},\"passes\":[{}],\"marks\":[{}],\
         \"detections\":[[{}],[{}]],\"beams\":[[{}],[{}]],\"ticks\":[{}]}}",
        SensorKind::Mechanical.spec().r50,
        SensorKind::Aesa.spec().r50,
        mark(&join),
        passes.join(","),
        marks.join(","),
        detections[0].join(","),
        detections[1].join(","),
        beams[0].join(","),
        beams[1].join(","),
        ticks.join(",")
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn detection_probability_follows_the_model() {
        assert!((detection_probability(75_000.0, 75_000.0, 1.0) - 0.5).abs() < 1e-9);
        // 가까울수록 잘 잡히고, 아주 멀면 오경보 확률에 가까워진다.
        assert!(detection_probability(40_000.0, 75_000.0, 1.0) > 0.9);
        assert!(detection_probability(150_000.0, 75_000.0, 1.0) < 0.01);
        assert!(
            detection_probability(150_000.0, 75_000.0, 4.0)
                > detection_probability(150_000.0, 75_000.0, 1.0)
        );
    }

    /// 가정한 조건에서는 AESA가 더 먼 거리에서 탐지하고 확정하며, 두 레이더 모두 결국 트랙을 만든다.
    #[test]
    fn aesa_detects_and_confirms_farther_out() {
        let mut scenario = Scenario::new(5);
        while scenario.outcomes.len() < 20 {
            scenario.step(0.05);
            if scenario.finished() {
                scenario.restart();
            }
        }
        let (mech_first, mech_confirm) = scenario.averages(0);
        let (aesa_first, aesa_confirm) = scenario.averages(1);
        assert!(
            aesa_first > mech_first + 30_000.0,
            "{aesa_first:.0} vs {mech_first:.0}"
        );
        assert!(
            aesa_confirm > mech_confirm + 30_000.0,
            "{aesa_confirm:.0} vs {mech_confirm:.0}"
        );
        assert!(
            scenario
                .outcomes
                .iter()
                .all(|o| o.confirm[0].is_some() && o.confirm[1].is_some())
        );
        for json in [scenario.snapshot_json(), timeline_json(5, None)] {
            assert_eq!(json.matches('{').count(), json.matches('}').count());
            assert_eq!(json.matches('[').count(), json.matches(']').count());
        }
    }

    /// 주사 손실은 AESA에만 있고, 정면에서는 없으며, 가장자리로 갈수록 커진다.
    #[test]
    fn scan_loss_only_affects_the_fixed_array() {
        assert_eq!(scan_loss(SensorKind::Mechanical, 60.0 * DEG), 1.0);
        assert_eq!(scan_loss(SensorKind::Aesa, 0.0), 1.0);
        assert!((scan_loss(SensorKind::Aesa, 60.0 * DEG) - 0.125).abs() < 1e-9);
        assert!(scan_loss(SensorKind::Aesa, 30.0 * DEG) > scan_loss(SensorKind::Aesa, 50.0 * DEG));
    }

    /// AESA 탐색은 한 프레임에 모든 칸을 정확히 한 번씩, 매번 다른 순서로 방문한다.
    #[test]
    fn aesa_search_visits_every_cell_once_per_frame() {
        let mut scenario = Scenario::new(9);
        let mut seen = Vec::new();
        let mut last = scenario.sensors[1].beam_az; // 시작 위치는 칸이 아니므로 세지 않는다
        for _ in 0..(2.2 / 0.001) as usize {
            scenario.step(0.001);
            let az = scenario.sensors[1].beam_az;
            if az != last {
                seen.push((az / DEG).round() as i32);
                last = az;
            }
        }
        // 한 프레임 남짓(2.2초) 동안 본 방위각은 30칸 전부이고, 순서는 왼쪽에서 오른쪽으로 정렬되어 있지 않다.
        let mut unique = seen.clone();
        unique.sort();
        unique.dedup();
        assert_eq!(unique.len(), CELLS as usize);
        let sorted = seen.windows(2).all(|w| w[0] <= w[1]);
        assert!(!sorted, "순서대로 스캔하고 있다: {seen:?}");
    }

    #[test]
    fn late_joining_aesa_detects_nothing_before_it_joins() {
        let mut scenario = Scenario::new(7);
        scenario.aesa_from_range = 140_000.0;
        while !scenario.finished() {
            scenario.step(0.05);
        }
        let first = scenario.sensors[1].first_detection.expect("AESA 첫 탐지");
        assert!(first.range <= 140_000.0, "합류 전에 탐지했다: {} m", first.range);
        // 기계식 레이더는 합류와 상관없이 처음부터 탐색한다
        assert!(scenario.sensors[0].passes > 20);
    }
}
