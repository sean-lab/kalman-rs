//! 다중 표적 장면: 표적 네 대가 함께 다가올 때, 레이더가 시간을 어떻게 나눠 쓰는지 비교한다.
//!
//! 같은 표적들을 레이더 세 대가 본다.
//!
//! - 기계식, 탐색하며 추적 (TWS): 안테나가 구역 전체를 계속 쓸고, 지나갈 때마다 트랙을 갱신한다.
//!   모든 표적을 보지만 갱신 간격이 한 프레임(4초)이다.
//! - 기계식, 단일 표적 추적 (STT): 첫 트랙이 확정되면 안테나를 그 표적에 고정한다.
//!   그 표적은 0.1초마다 갱신되어 정확하지만, 탐색을 멈추므로 나머지 표적은 보이지 않는다.
//! - AESA: 탐색 빔과 추적 빔을 번갈아 보낸다. 탐색을 계속하면서 모든 트랙을 필요한 만큼 자주 갱신한다.
//!
//! 레이더와 측정의 가정값은 [`crate::intercept`]와 같다. **모든 성능 수치는 설명용 가정값이다.**

use crate::filter::Motion;
use crate::intercept::{
    ANGLE_SIGMA, AZ_LIMIT, BARS, CELL, CELLS, CONFIRM_LOOK_INTERVAL, DEG, MAX_RANGE, MAX_REVISIT,
    MIN_REVISIT, OWN_SPEED, RANGE_SIGMA, REVISIT_SIGMA_GROWTH, SensorKind, TARGET_SPEED,
    TRACK_BEAM_HALF_WIDTH, TRACK_DWELL, TRACK_SNR_GAIN, detection_probability, scan_loss,
};
use crate::model::{h, to_cartesian, wrap_angle};
use crate::rng::Rng;
use crate::tracker::{Status, Tracker, TrackerConfig};
use nalgebra::{Matrix3, Vector3, Vector6};
use std::collections::VecDeque;
use std::fmt::Write;

/// 표적 수
pub const TARGETS: usize = 4;
/// 가장 가까운 표적의 시작 거리 [m]와, 나머지가 그보다 더 멀리 있는 정도 [m]
const START_RANGE: f64 = 115_000.0;
const RANGE_SPREAD: f64 = 20_000.0;
/// 가장 가까운 표적이 이 거리 안으로 들어오면 한 회를 끝낸다 [m]
const END_RANGE: f64 = 15_000.0;
/// 단일 표적 추적 중의 측정 간격 [s]과 안테나 빔의 반폭
const LOCK_INTERVAL: f64 = 0.1;
const LOCK_BEAM_HALF_WIDTH: f64 = 1.5 * DEG;
/// 확정 트랙이 참값에서 이 거리 안에 있으면 그 표적을 추적 중이라고 본다 [m]
const SCORE_RADIUS: f64 = 2_000.0;
/// 화면의 '표적별 측정 시각' 타임라인이 보여 주는 시간 [s]
const HIT_WINDOW: f64 = 20.0;
/// 정확도를 비교하는 구간: 가장 가까운 표적이 이 거리 안에 있을 때 [m]
const SCORE_RANGE: f64 = 45_000.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// 기계식, 탐색하며 추적
    MechScan,
    /// 기계식, 단일 표적 추적
    MechLock,
    Aesa,
}

impl Mode {
    fn kind(self) -> SensorKind {
        match self {
            Mode::Aesa => SensorKind::Aesa,
            _ => SensorKind::Mechanical,
        }
    }

    fn key(self) -> &'static str {
        match self {
            Mode::MechScan => "scan",
            Mode::MechLock => "lock",
            Mode::Aesa => "aesa",
        }
    }
}

pub struct Target {
    pub pos: Vector3<f64>,
    pub vel: Vector3<f64>,
    turn_rate: f64,
    next_turn: f64,
}

impl Target {
    fn az(&self) -> f64 {
        self.pos[0].atan2(self.pos[1])
    }
}

/// 상대 위치가 곧장 원점으로 줄어드는 지면 기준 진행 방향.
///
/// 자기 전투기도 앞으로 움직이므로, 표적이 지금의 원점을 향해 날면 점점 옆으로 비껴 간다.
/// 상대 속도(표적 속도 − 자기 속도)가 원점을 향하도록 방향을 정한다.
fn closing_heading(pos: &Vector3<f64>) -> f64 {
    let d = (pos[0] * pos[0] + pos[1] * pos[1]).sqrt();
    let (ux, uy) = (-pos[0] / d, -pos[1] / d);
    let along = OWN_SPEED * uy;
    let lambda =
        -along + (along * along - OWN_SPEED * OWN_SPEED + TARGET_SPEED * TARGET_SPEED).sqrt();
    (OWN_SPEED + lambda * uy).atan2(lambda * ux)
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

/// 표적 하나에 대한 채점
#[derive(Clone, Copy, Default)]
struct Score {
    /// 처음 확정 트랙이 붙은 시각과 그때의 거리
    confirm: Option<(f64, f64)>,
    /// 지금 확정 트랙이 붙어 있는가, 그 트랙의 오차 [m]
    tracked: bool,
    error: f64,
    /// 추적된 시간 [s]
    tracked_time: f64,
    /// 비교 구간에서의 오차 제곱 합과 표본 수
    sq_error: f64,
    samples: u32,
    /// 갱신 횟수 (비교 구간)
    updates: u32,
}

pub struct Radar {
    pub mode: Mode,
    tracker: Tracker,
    beam_az: f64,
    direction: f64,
    bar: u32,
    order: Vec<u32>,
    dwell_index: usize,
    search_clock: f64,
    load: f64,
    /// 단일 표적 추적: 고정한 트랙의 id와, 그 트랙이 가리키는 표적 번호
    lock: Option<(u32, usize)>,
    lock_clock: f64,
    detections: VecDeque<Detection>,
    beams: VecDeque<Beam>,
    /// 최근에 측정한 순간과 그 표적 번호. 화면의 '표적별 측정 시각' 타임라인에 쓴다.
    hits: VecDeque<(f64, usize)>,
    rng: Rng,
    scores: [Score; TARGETS],
    /// 추적 중인 표적 수를 시간에 대해 적분한 값
    tracked_integral: f64,
}

impl Radar {
    fn new(mode: Mode, seed: u64) -> Self {
        let kind = mode.kind();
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
            mode,
            tracker: Tracker::new(cfg),
            beam_az: -AZ_LIMIT,
            direction: 1.0,
            bar: 0,
            order: (0..CELLS * BARS).collect(),
            dwell_index: 0,
            search_clock: 0.0,
            load: 0.0,
            lock: None,
            lock_clock: 0.0,
            detections: VecDeque::new(),
            beams: VecDeque::new(),
            hits: VecDeque::new(),
            rng: Rng::new(seed),
            scores: [Score::default(); TARGETS],
            tracked_integral: 0.0,
        }
    }

    /// 표적 `target`을 측정한다. 측정 시각을 타임라인용으로 남긴다.
    fn measure(&mut self, truth: &Vector3<f64>, t: f64, target: usize) -> Vector3<f64> {
        self.hits.push_back((t, target));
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
        z
    }

    /// 겨냥한 지점 `aim`의 빔 안에 있는 표적 가운데 가장 가까운 것의 번호.
    fn target_in_beam(targets: &[Target], aim: &Vector3<f64>, half_width: f64) -> Option<usize> {
        targets
            .iter()
            .enumerate()
            .filter_map(|(j, g)| {
                let angle = (g.pos.dot(aim) / (g.pos.norm() * aim.norm()))
                    .clamp(-1.0, 1.0)
                    .acos();
                (angle < half_width && (g.pos.norm() - aim.norm()).abs() < 3_000.0)
                    .then_some((j, angle))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(j, _)| j)
    }

    /// 탐색 빔이 방위각 구간 [lo, hi)를 비췄을 때: 그 안의 표적을 확률적으로 탐지한다.
    fn search_hits(&mut self, targets: &[Target], lo: f64, hi: f64, t: f64) {
        let kind = self.mode.kind();
        for (j, g) in targets.iter().enumerate() {
            let az = g.az();
            if !(lo..hi).contains(&az) || az.abs() >= AZ_LIMIT {
                continue;
            }
            let pd = detection_probability(g.pos.norm(), kind.spec().r50, scan_loss(kind, az));
            if self.rng.uniform() < pd {
                let z = self.measure(&g.pos, t, j);
                self.tracker.process(&z, t);
            }
        }
    }

    fn step(&mut self, targets: &[Target], t: f64, dt: f64, scoring: bool) {
        let spec = self.mode.kind().spec();
        // 고정한 트랙이 사라졌으면 탐색으로 돌아간다.
        if let Some((id, _)) = self.lock
            && !self.tracker.tracks.iter().any(|k| k.id == id)
        {
            self.lock = None;
        }
        match (self.mode, self.lock) {
            (Mode::MechLock, Some((id, _))) => self.stare(targets, id, t, dt),
            (Mode::MechScan | Mode::MechLock, _) => {
                // 안테나를 한 틱만큼 돌린다. 구역 끝에 닿으면 방향을 바꾸고 다음 줄로 넘어간다.
                let prev = self.beam_az;
                let mut next = prev + self.direction * spec.scan_rate * dt;
                if self.bar == 0 {
                    self.search_hits(targets, prev.min(next), prev.max(next), t);
                }
                if next.abs() >= AZ_LIMIT {
                    next = AZ_LIMIT * next.signum();
                    self.direction = -self.direction;
                    self.bar = (self.bar + 1) % BARS;
                }
                self.beam_az = next;
            }
            (Mode::Aesa, _) => {
                let looks = self.track_looks(targets, spec.r50, t);
                let used = (looks as f64 * TRACK_DWELL / dt).min(0.9);
                self.load += (used - self.load) * (dt / 2.0).min(1.0);
                self.search_clock += dt * (1.0 - used);
                let dwell = 2.0 * AZ_LIMIT * BARS as f64 / spec.scan_rate / (CELLS * BARS) as f64;
                while self.search_clock >= dwell {
                    self.search_clock -= dwell;
                    if self.dwell_index == 0 {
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
                    if self.bar == 0 {
                        self.search_hits(targets, left, left + CELL, t);
                    }
                }
            }
        }

        self.tracker.prune(t, MAX_RANGE * 1.2);
        // 단일 표적 추적 레이더: 첫 확정 트랙에 안테나를 고정한다.
        if self.mode == Mode::MechLock
            && self.lock.is_none()
            && let Some(track) = self
                .tracker
                .tracks
                .iter()
                .find(|k| k.status == Status::Confirmed)
        {
            let p = track.position_at(t);
            let nearest = (0..targets.len())
                .min_by(|&a, &b| {
                    (targets[a].pos - p)
                        .norm()
                        .total_cmp(&(targets[b].pos - p).norm())
                })
                .unwrap_or(0);
            self.lock = Some((track.id, nearest));
            self.lock_clock = 0.0;
        }
        self.score(targets, t, dt, scoring);
        while self.detections.front().is_some_and(|d| t - d.t > 10.0) {
            self.detections.pop_front();
        }
        while self.hits.front().is_some_and(|h| t - h.0 > HIT_WINDOW) {
            self.hits.pop_front();
        }
        while self.beams.front().is_some_and(|b| t - b.t > 0.6) {
            self.beams.pop_front();
        }
    }

    /// 단일 표적 추적: 안테나를 트랙의 예측 위치에 고정하고 0.1초마다 측정한다. 탐색은 하지 않는다.
    fn stare(&mut self, targets: &[Target], id: u32, t: f64, dt: f64) {
        let Some(i) = self.tracker.tracks.iter().position(|k| k.id == id) else {
            return;
        };
        let aim = self.tracker.tracks[i].position_at(t);
        self.beam_az = aim[0].atan2(aim[1]);
        self.bar = 0;
        self.lock_clock += dt;
        if self.lock_clock < LOCK_INTERVAL {
            return;
        }
        self.lock_clock -= LOCK_INTERVAL;
        let kind = self.mode.kind();
        let mut hit = false;
        if let Some(j) = Self::target_in_beam(targets, &aim, LOCK_BEAM_HALF_WIDTH) {
            let truth = targets[j].pos;
            let pd = detection_probability(truth.norm(), kind.spec().r50, TRACK_SNR_GAIN);
            if self.rng.uniform() < pd {
                let z = self.measure(&truth, t, j);
                hit = self.tracker.update_track(i, &z, t);
            }
        }
        self.tracker.tracks[i].last_look = t;
        self.beams.push_back(Beam { aim, t, hit });
    }

    /// AESA 확인·추적 빔 ([`crate::intercept`]와 같은 규칙, 표적만 여러 대).
    fn track_looks(&mut self, targets: &[Target], r50: f64, t: f64) -> usize {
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
            let mut hit = false;
            if let Some(j) = Self::target_in_beam(targets, &aim, TRACK_BEAM_HALF_WIDTH) {
                let truth = targets[j].pos;
                let gain = TRACK_SNR_GAIN * scan_loss(SensorKind::Aesa, targets[j].az());
                if self.rng.uniform() < detection_probability(truth.norm(), r50, gain) {
                    let z = self.measure(&truth, t, j);
                    hit = self.tracker.update_track(i, &z, t);
                }
            }
            self.tracker.tracks[i].last_look = t;
            self.beams.push_back(Beam { aim, t, hit });
            looks += 1;
        }
        looks
    }

    /// 표적마다 가장 가까운 확정 트랙을 찾아 채점한다.
    fn score(&mut self, targets: &[Target], t: f64, dt: f64, scoring: bool) {
        for (j, g) in targets.iter().enumerate() {
            let best = self
                .tracker
                .tracks
                .iter()
                .filter(|k| k.status == Status::Confirmed)
                .map(|k| ((k.position_at(t) - g.pos).norm(), k.last_update == t))
                .min_by(|a, b| a.0.total_cmp(&b.0));
            let s = &mut self.scores[j];
            s.tracked = false;
            if let Some((error, updated)) = best
                && error < SCORE_RADIUS
            {
                s.tracked = true;
                s.error = error;
                s.tracked_time += dt;
                self.tracked_integral += dt;
                if s.confirm.is_none() {
                    s.confirm = Some((t, g.pos.norm()));
                }
                if scoring {
                    s.sq_error += error * error;
                    s.samples += 1;
                    s.updates += updated as u32;
                }
            }
        }
    }

    fn tracked_count(&self) -> usize {
        self.scores.iter().filter(|s| s.tracked).count()
    }

    fn json(&self, t: f64) -> String {
        let dets: Vec<String> = self
            .detections
            .iter()
            .map(|d| format!("[{:.0},{:.0},{:.2}]", d.pos[0], d.pos[1], t - d.t))
            .collect();
        let beams: Vec<String> = self
            .beams
            .iter()
            .map(|b| {
                format!(
                    "[{:.0},{:.0},{:.2},{}]",
                    b.aim[0],
                    b.aim[1],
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
                let p = k.position_at(t);
                let hist: Vec<String> = k
                    .history
                    .iter()
                    .map(|p| format!("[{:.0},{:.0}]", p[0], p[1]))
                    .collect();
                format!(
                    "{{\"id\":{},\"confirmed\":{},\"locked\":{},\"age\":{:.2},\"sigma\":{:.0},\"p\":[{:.0},{:.0}],\"hist\":[{}]}}",
                    k.id,
                    k.status == Status::Confirmed,
                    self.lock.is_some_and(|(id, _)| id == k.id),
                    t - k.last_update,
                    k.sigma_at(t),
                    p[0],
                    p[1],
                    hist.join(",")
                )
            })
            .collect();
        let scores: Vec<String> = self
            .scores
            .iter()
            .map(|s| {
                format!(
                    "{{\"tracked\":{},\"err\":{:.0},\"confirm\":{}}}",
                    s.tracked,
                    s.error,
                    s.confirm
                        .map_or("null".to_string(), |(_, r)| format!("{r:.0}"))
                )
            })
            .collect();
        let hits: Vec<String> = self
            .hits
            .iter()
            .map(|(at, j)| format!("[{:.2},{j}]", t - at))
            .collect();
        format!(
            "{{\"mode\":\"{}\",\"hits\":[{}],\"beamAz\":{:.4},\"bar\":{},\"load\":{:.1},\"locked\":{},\"lockTarget\":{},\"tracked\":{},\
             \"detections\":[{}],\"beams\":[{}],\"tracks\":[{}],\"scores\":[{}]}}",
            self.mode.key(),
            hits.join(","),
            self.beam_az,
            self.bar,
            100.0 * self.load,
            self.lock.is_some(),
            self.lock.map_or(-1, |(_, j)| j as i32),
            self.tracked_count(),
            dets.join(","),
            beams.join(","),
            tracks.join(","),
            scores.join(",")
        )
    }
}

/// 한 회의 결과 (레이더 세 대)
#[derive(Clone, Copy, Default)]
pub struct Outcome {
    /// 끝날 때 추적 중인 표적 수
    pub tracked_at_end: [usize; 3],
    /// 회 전체에서 평균적으로 추적한 표적 수
    pub mean_tracked: [f64; 3],
    /// 단일 표적 추적 레이더가 고정한 표적에 대한 오차 (비교 구간, RMSE) [m]. 추적하지 못했으면 None.
    pub primary_rmse: [Option<f64>; 3],
    /// 같은 표적의 비교 구간 평균 갱신 간격 [s]
    pub primary_interval: [Option<f64>; 3],
    /// 모든 표적에 처음 확정 트랙이 붙었을 때, 가장 가까운 표적의 거리 [m]. 끝까지 못 했으면 None.
    pub all_confirmed_range: [Option<f64>; 3],
}

pub struct Scenario {
    pub t: f64,
    pub run: u32,
    pub speed: f64,
    seed: u64,
    pub targets: Vec<Target>,
    pub radars: [Radar; 3],
    rng: Rng,
    pause: f64,
    /// 비교 구간(가장 가까운 표적이 45 km 안)에 들어온 뒤 흐른 시간 [s]
    scoring_time: f64,
    all_confirmed: [Option<f64>; 3],
    pub outcomes: Vec<Outcome>,
}

impl Scenario {
    pub fn new(seed: u64) -> Self {
        let mut rng = Rng::new(seed);
        let targets = Self::spawn(&mut rng);
        Self {
            t: 0.0,
            run: 1,
            speed: 4.0,
            seed,
            targets,
            radars: Self::radars(seed),
            rng,
            pause: 0.0,
            scoring_time: 0.0,
            all_confirmed: [None; 3],
            outcomes: Vec::new(),
        }
    }

    fn radars(seed: u64) -> [Radar; 3] {
        [
            Radar::new(Mode::MechScan, seed.wrapping_add(11)),
            Radar::new(Mode::MechLock, seed.wrapping_add(22)),
            Radar::new(Mode::Aesa, seed.wrapping_add(33)),
        ]
    }

    /// 기수 정면 ±40° 안에 네 대가 간격을 두고 퍼져서, 115~135 km 거리에서 이쪽을 향해 날아온다.
    fn spawn(rng: &mut Rng) -> Vec<Target> {
        let shift = rng.range(-8.0, 8.0);
        (0..TARGETS)
            .map(|j| {
                let az = (-30.0 + 20.0 * j as f64 + shift + rng.range(-4.0, 4.0)) * DEG;
                let range = START_RANGE + rng.range(0.0, RANGE_SPREAD);
                let pos = Vector3::new(range * az.sin(), range * az.cos(), 1_000.0);
                let heading = closing_heading(&pos) + rng.range(-3.0, 3.0) * DEG;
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
            })
            .collect()
    }

    pub fn restart(&mut self) {
        self.run += 1;
        self.t = 0.0;
        self.pause = 0.0;
        self.scoring_time = 0.0;
        self.all_confirmed = [None; 3];
        self.targets = Self::spawn(&mut self.rng);
        self.radars = Self::radars(self.seed.wrapping_add(1000 * self.run as u64));
    }

    pub fn finished(&self) -> bool {
        self.pause > 0.0
    }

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

    fn nearest_range(&self) -> f64 {
        self.targets
            .iter()
            .map(|g| g.pos.norm())
            .fold(f64::INFINITY, f64::min)
    }

    pub fn step(&mut self, dt: f64) {
        self.t += dt;
        let t = self.t;
        for g in &mut self.targets {
            // 가끔 완만하게 방향을 틀고, 정면에서 너무 벗어나면 다시 이쪽으로 돌린다.
            if t >= g.next_turn {
                let options = [-1.5, 0.0, 0.0, 1.5];
                g.turn_rate = options[(self.rng.uniform() * 4.0) as usize % 4] * DEG;
                g.next_turn = t + self.rng.range(8.0, 20.0);
            }
            let off = wrap_angle(closing_heading(&g.pos) - g.vel[1].atan2(g.vel[0]));
            if off.abs() > 10.0 * DEG {
                g.turn_rate = 1.5 * DEG * off.signum();
            }
            let (sin, cos) = (g.turn_rate * dt).sin_cos();
            let (vx, vy) = (g.vel[0], g.vel[1]);
            g.vel[0] = vx * cos - vy * sin;
            g.vel[1] = vx * sin + vy * cos;
            g.pos += (g.vel - Vector3::new(0.0, OWN_SPEED, 0.0)) * dt;
        }
        let nearest = self.nearest_range();
        let scoring = nearest < SCORE_RANGE;
        if scoring {
            self.scoring_time += dt;
        }
        for (i, radar) in self.radars.iter_mut().enumerate() {
            radar.step(&self.targets, t, dt, scoring);
            if self.all_confirmed[i].is_none() && radar.scores.iter().all(|s| s.confirm.is_some()) {
                self.all_confirmed[i] = Some(nearest);
            }
        }
        if nearest < END_RANGE || t > 600.0 {
            self.outcomes.push(self.outcome());
            self.pause = 4.0;
        }
    }

    fn outcome(&self) -> Outcome {
        // 정확도를 비교할 표적: 단일 표적 추적 레이더가 고정한 표적 (없으면 가장 가까운 표적)
        let primary = self.radars[1].lock.map(|(_, j)| j).unwrap_or_else(|| {
            (0..TARGETS)
                .min_by(|&a, &b| {
                    self.targets[a]
                        .pos
                        .norm()
                        .total_cmp(&self.targets[b].pos.norm())
                })
                .unwrap_or(0)
        });
        let mut out = Outcome::default();
        for (i, radar) in self.radars.iter().enumerate() {
            out.tracked_at_end[i] = radar.tracked_count();
            out.mean_tracked[i] = radar.tracked_integral / self.t.max(1e-9);
            let s = &radar.scores[primary];
            // 비교 구간의 절반 이상을 추적했을 때만 정확도를 센다.
            if s.samples as f64 * 0.05 > 0.5 * self.scoring_time {
                out.primary_rmse[i] = Some((s.sq_error / s.samples as f64).sqrt());
                out.primary_interval[i] =
                    (s.updates > 0).then(|| s.samples as f64 * 0.05 / s.updates as f64);
            }
            out.all_confirmed_range[i] = self.all_confirmed[i];
        }
        out
    }

    pub fn snapshot_json(&self) -> String {
        let targets: Vec<String> = self
            .targets
            .iter()
            .map(|g| {
                format!(
                    "{{\"p\":[{:.0},{:.0}],\"heading\":{:.4},\"range\":{:.0}}}",
                    g.pos[0],
                    g.pos[1],
                    g.vel[1].atan2(g.vel[0]),
                    g.pos.norm()
                )
            })
            .collect();
        let radars: Vec<String> = self.radars.iter().map(|r| r.json(self.t)).collect();
        let n = self.outcomes.len().max(1) as f64;
        let avg: Vec<String> = (0..3)
            .map(|i| {
                let end: f64 = self
                    .outcomes
                    .iter()
                    .map(|o| o.tracked_at_end[i] as f64)
                    .sum();
                let mean: f64 = self.outcomes.iter().map(|o| o.mean_tracked[i]).sum();
                let rmse: Vec<f64> = self
                    .outcomes
                    .iter()
                    .filter_map(|o| o.primary_rmse[i])
                    .collect();
                format!(
                    "{{\"end\":{:.2},\"mean\":{:.2},\"rmse\":{}}}",
                    end / n,
                    mean / n,
                    if rmse.is_empty() {
                        "null".to_string()
                    } else {
                        format!("{:.0}", rmse.iter().sum::<f64>() / rmse.len() as f64)
                    }
                )
            })
            .collect();
        format!(
            "{{\"t\":{:.2},\"run\":{},\"speed\":{},\"finished\":{},\"maxRange\":{},\"azLimit\":{AZ_LIMIT:.4},\
             \"targets\":[{}],\"radars\":[{}],\"runs\":{},\"avg\":[{}]}}",
            self.t,
            self.run,
            self.speed,
            self.finished(),
            START_RANGE + RANGE_SPREAD + 5_000.0,
            targets.join(","),
            radars.join(","),
            self.outcomes.len(),
            avg.join(",")
        )
    }
}

/// 시네마틱 화면용 기록: 한 회를 틱(0.05초)마다 적은 JSON.
pub fn timeline_json(seed: u64) -> String {
    const DT: f64 = 0.05;
    let mut scenario = Scenario::new(seed);
    let mut ticks: Vec<String> = Vec::new();
    let mut detections: [Vec<String>; 3] = Default::default();
    let mut beams: [Vec<String>; 3] = Default::default();
    while !scenario.finished() {
        scenario.step(DT);
        let t = scenario.t;
        let mut tick = String::from("[[");
        for (j, g) in scenario.targets.iter().enumerate() {
            let _ = write!(
                tick,
                "{}[{:.0},{:.0},{:.4}]",
                if j > 0 { "," } else { "" },
                g.pos[0],
                g.pos[1],
                g.vel[1].atan2(g.vel[0])
            );
        }
        tick.push(']');
        for (i, radar) in scenario.radars.iter().enumerate() {
            let tracks: Vec<String> = radar
                .tracker
                .tracks
                .iter()
                .map(|k| {
                    let p = k.position_at(t);
                    format!(
                        "[{:.0},{:.0},{:.0},{}]",
                        p[0],
                        p[1],
                        k.sigma_at(t),
                        (k.status == Status::Confirmed) as u8
                    )
                })
                .collect();
            let _ = write!(
                tick,
                ",[{:.4},{},{},[{}]]",
                radar.beam_az,
                radar.lock.map_or(-1, |(_, j)| j as i32),
                radar.tracked_count(),
                tracks.join(",")
            );
            for d in radar.detections.iter().filter(|d| d.t == t) {
                detections[i].push(format!("[{t:.2},{:.0},{:.0}]", d.pos[0], d.pos[1]));
            }
            for b in radar.beams.iter().filter(|b| b.t == t) {
                beams[i].push(format!(
                    "[{t:.2},{:.0},{:.0},{}]",
                    b.aim[0], b.aim[1], b.hit as u8
                ));
            }
        }
        tick.push(']');
        ticks.push(tick);
    }
    let o = scenario.outcomes.last().copied().unwrap_or_default();
    let lock_time = scenario.radars[1]
        .lock
        .and_then(|(_, j)| scenario.radars[1].scores[j].confirm)
        .map_or("null".to_string(), |(t, r)| {
            format!("{{\"t\":{t:.2},\"range\":{r:.0}}}")
        });
    format!(
        "{{\"dt\":{DT},\"seed\":{seed},\"ownSpeed\":{OWN_SPEED},\"azLimit\":{AZ_LIMIT:.4},\"lock\":{lock_time},\
         \"lockTarget\":{},\"trackedAtEnd\":[{},{},{}],\
         \"detections\":[[{}],[{}],[{}]],\"beams\":[[{}],[{}],[{}]],\"ticks\":[{}]}}",
        scenario.radars[1].lock.map_or(-1, |(_, j)| j as i32),
        o.tracked_at_end[0],
        o.tracked_at_end[1],
        o.tracked_at_end[2],
        detections[0].join(","),
        detections[1].join(","),
        detections[2].join(","),
        beams[0].join(","),
        beams[1].join(","),
        beams[2].join(","),
        ticks.join(",")
    )
}

/// 시네마틱에 쓸 회차를 고르기 위한 요약: 레이더별로 추적 표적 수가 1, 2, 3, 4가 된 시각과 고정 시각.
pub fn timeline_summary(seed: u64) -> String {
    let mut scenario = Scenario::new(seed);
    let mut reached = [[f64::NAN; TARGETS]; 3];
    let mut lock = f64::NAN;
    while !scenario.finished() {
        scenario.step(0.05);
        for (i, radar) in scenario.radars.iter().enumerate() {
            let n = radar.tracked_count();
            for slot in reached[i].iter_mut().take(n) {
                if slot.is_nan() {
                    *slot = scenario.t;
                }
            }
            if i == 1 && lock.is_nan() && radar.lock.is_some() {
                lock = scenario.t;
            }
        }
    }
    let o = scenario.outcomes[0];
    format!(
        "TWS {:?} STT 고정 {lock:.0}s (T{}) AESA {:?} 끝 {:.0}s, 끝날 때 {:?}",
        reached[0].map(|t| t.round()),
        scenario.radars[1].lock.map_or(0, |(_, j)| j + 1),
        reached[2].map(|t| t.round()),
        scenario.t,
        o.tracked_at_end
    )
}

/// 화면 없이 여러 회를 돌린 결과.
pub fn run_many(seed: u64, runs: usize) -> Vec<Outcome> {
    let mut scenario = Scenario::new(seed);
    while scenario.outcomes.len() < runs {
        scenario.step(0.05);
        if scenario.finished() {
            scenario.restart();
        }
    }
    scenario.outcomes
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mean(v: impl Iterator<Item = f64>) -> f64 {
        let v: Vec<f64> = v.collect();
        v.iter().sum::<f64>() / v.len().max(1) as f64
    }

    /// 단일 표적 추적은 한 대만 붙잡고, 탐색하며 추적하는 두 레이더는 네 대를 모두 추적한다.
    #[test]
    fn lock_mode_tracks_one_target_while_the_others_track_all() {
        let outcomes = run_many(3, 30);
        let end = |i: usize| mean(outcomes.iter().map(|o| o.tracked_at_end[i] as f64));
        assert!(end(0) > 3.5, "기계식 TWS: {}", end(0));
        assert!((end(1) - 1.0).abs() < 0.2, "기계식 STT: {}", end(1));
        assert!(end(2) > 3.8, "AESA: {}", end(2));
    }

    /// 고정한 표적에 대해서는 단일 표적 추적이 탐색하며 추적하는 기계식보다 정확하다.
    #[test]
    fn lock_mode_is_more_accurate_on_its_one_target() {
        let outcomes = run_many(3, 30);
        let rmse = |i: usize| mean(outcomes.iter().filter_map(|o| o.primary_rmse[i]));
        assert!(rmse(1) < 0.6 * rmse(0), "{} vs {}", rmse(1), rmse(0));
        // AESA는 탐색을 계속하면서도 기계식 TWS보다 정확하다.
        assert!(rmse(2) < rmse(0), "{} vs {}", rmse(2), rmse(0));
    }

    /// AESA는 기계식보다 먼 거리에서 네 대를 모두 확정한다.
    #[test]
    fn aesa_confirms_all_targets_farther_out() {
        let outcomes = run_many(3, 30);
        let all = |i: usize| {
            mean(
                outcomes
                    .iter()
                    .map(|o| o.all_confirmed_range[i].unwrap_or(0.0)),
            )
        };
        assert!(all(2) > all(0) + 30_000.0, "{} vs {}", all(2), all(0));
        let json = Scenario::new(3).snapshot_json();
        assert_eq!(json.matches('{').count(), json.matches('}').count());
        let json = timeline_json(3);
        assert_eq!(json.matches('[').count(), json.matches(']').count());
    }
}
