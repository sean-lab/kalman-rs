//! 시뮬레이션: 같은 항공기들을 기계식 레이더와 AESA 레이더가 동시에 본다.
//!
//! 두 레이더는 측정 정밀도가 같고, 뒤에 붙은 추적기(표적마다 EKF)도 같다.
//! 다른 것은 빔을 어디로, 얼마나 자주 보낼 수 있는가뿐이다.
//!
//! - 기계식: 안테나가 4초에 한 바퀴 돈다. 표적은 안테나가 지나갈 때만, 즉 4초에 한 번 측정된다.
//! - AESA: 빔을 전자적으로 즉시 돌린다. 탐색 빔이 한 바퀴 스캔하는 동안, 이미 잡은 트랙에는
//!   추적 빔을 따로 보내 훨씬 자주 측정한다. 언제 다시 볼지는 필터의 불확실성 P로 정한다.
//!
//! 단순화: AESA는 360°를 볼 수 있다고 가정했고(실제로는 면마다 시야각이 제한된다),
//! 신호 수준(SNR, 빔 폭에 따른 정밀도 차이)은 다루지 않는다.

use crate::filter::Motion;
use crate::model::{h, to_cartesian, wrap_angle};
use crate::rng::Rng;
use crate::tracker::{Status, Tracker, TrackerConfig};
use nalgebra::{Matrix3, Vector3, Vector6};
use std::collections::VecDeque;
use std::f64::consts::TAU;
use std::fmt::Write;

const DEG: f64 = TAU / 360.0;

/// 탐색 빔(또는 안테나)이 한 바퀴 도는 기본 시간 [s]
pub const SCAN_PERIOD: f64 = 4.0;
/// 탐지 거리 [m]
pub const MAX_RANGE: f64 = 40_000.0;
/// 거리 잡음 [m]
const RANGE_SIGMA: f64 = 50.0;
/// 방위각·고각 잡음 [rad]
const ANGLE_SIGMA: f64 = 0.3 * DEG;
/// 탐색 중 탐지 확률
const SEARCH_PD: f64 = 0.9;
/// 탐색 한 바퀴당 평균 오탐(클러터) 개수
const CLUTTER_PER_SCAN: f64 = 1.0;
const TARGET_COUNT: usize = 7;

// ── AESA 추적 빔 ──
/// 추적 빔으로 겨냥했을 때의 탐지 확률
const TRACK_PD: f64 = 0.95;
/// 추적 빔의 반폭 [rad]. 표적이 예측 방향에서 이보다 벗어나 있으면 놓친다.
const TRACK_BEAM_HALF_WIDTH: f64 = 1.0 * DEG;
/// 추적 빔 한 번에 쓰는 시간 [s]. 이만큼 탐색이 느려진다.
const TRACK_DWELL: f64 = 0.01;
/// 임시 트랙을 확인하러 다시 보는 간격 [s]
const CONFIRM_LOOK_INTERVAL: f64 = 0.3;
/// AESA 탐색 빔 위치의 수. 360°를 3° 칸 120개로 나눈다.
const AESA_SEARCH_CELLS: usize = 120;
/// 탐색 빔 한 칸에 머무는 시간 [s]. 120칸을 한 번씩 다 보는 탐색 프레임이 SCAN_PERIOD(4초)가 된다.
const AESA_SEARCH_DWELL: f64 = SCAN_PERIOD / AESA_SEARCH_CELLS as f64;
/// 확정 트랙 재방문 간격의 하한과 상한 [s]
const MIN_REVISIT: f64 = 0.4;
const MAX_REVISIT: f64 = 2.0;
/// 예측 불확실성이 갱신 직후의 이 배수를 넘으면 다시 본다.
const REVISIT_SIGMA_GROWTH: f64 = 1.3;

/// 기록 간격 [s]과 길이 (60초)
const SAMPLE_INTERVAL: f64 = 0.1;
const SERIES_LEN: usize = 600;
/// 트랙과 표적을 같은 것으로 보는 최대 거리 [m] (채점과 화면 표시용. 추적기는 쓰지 않는다)
const MATCH_RADIUS: f64 = 2_500.0;

pub struct Target {
    pos: Vector3<f64>,
    vel: Vector3<f64>,
    /// 선회율 [rad/s]. 0이면 직선 비행.
    turn_rate: f64,
    /// 다음에 기동을 바꾸는 시각 [s]
    next_maneuver: f64,
}

struct Detection {
    pos: Vector3<f64>,
    t: f64,
}

/// 화면에 그릴 추적 빔 한 번
struct Beam {
    aim: Vector3<f64>,
    t: f64,
    hit: bool,
}

/// 표적 하나에 대한 0.1초 간격 기록
struct Sample {
    t: f64,
    /// 트랙 위치와 참값의 거리 [m]. 확정 트랙이 없으면 None.
    err: Option<f64>,
    /// 필터가 스스로 계산한 위치 σ [m]
    sigma: Option<f64>,
    /// 이 구간에 측정값으로 갱신됐는가
    updated: bool,
    /// IMM이 계산한 선회 확률 (좌선회 + 우선회). 등속 EKF면 None.
    turn_prob: Option<f64>,
    /// 표적이 실제로 선회 중인가
    truth_turning: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RadarKind {
    Mechanical,
    Aesa,
}

pub struct Radar {
    pub kind: RadarKind,
    pub motion: Motion,
    pub tracker: Tracker,
    /// 탐색 빔 방향 (수학 각도: 동쪽 0, 반시계 +). 기계식은 시계 방향으로 돌고,
    /// AESA는 마지막으로 본 탐색 칸의 가운데를 가리킨다.
    sweep: f64,
    /// AESA 탐색 순서: 프레임마다 120칸을 새로 섞어 그 순서대로 본다.
    search_order: Vec<usize>,
    search_cursor: usize,
    /// 다음 탐색 칸으로 넘어가기 전까지 남은 탐색 시간 [s]
    search_budget: f64,
    /// 최근에 본 탐색 칸 (가운데 방위각, 시각). 화면에 잠깐 남는다.
    search_marks: VecDeque<(f64, f64)>,
    /// 추적 빔에 쓰는 시간의 비율 (0~1, 이동 평균)
    load: f64,
    detections: VecDeque<Detection>,
    beams: VecDeque<Beam>,
    rng: Rng,
    series: Vec<VecDeque<Sample>>,
    // 채점용 누적값
    raw_sq: f64,
    raw_n: u64,
    err_sq: f64,
    err_n: u64,
    missed: u64,
    upd_sq: f64,
    upd_n: u64,
}

pub struct Stats {
    /// 측정값 자체의 오차 (측정 순간)
    pub raw_rmse: f64,
    /// 갱신 직후의 추적 오차
    pub update_rmse: f64,
    /// 갱신 사이의 예측 구간까지 포함해 0.1초마다 측정한 추적 오차
    pub track_rmse: f64,
    pub untracked_pct: f64,
    pub mean_interval: f64,
    pub mean_confirm: f64,
    pub load_pct: f64,
}

impl Radar {
    fn new(kind: RadarKind, motion: Motion, seed: u64) -> Self {
        let r = Matrix3::from_diagonal(&Vector3::new(
            RANGE_SIGMA.powi(2),
            ANGLE_SIGMA.powi(2),
            ANGLE_SIGMA.powi(2),
        ));
        let cfg = match kind {
            RadarKind::Mechanical => TrackerConfig {
                r,
                motion,
                min_interval: 0.5 * SCAN_PERIOD,
                tentative_timeout: 2.5 * SCAN_PERIOD,
                confirmed_timeout: 4.5 * SCAN_PERIOD,
                init_speed_sigma: 250.0,
            },
            RadarKind::Aesa => TrackerConfig {
                r,
                motion,
                min_interval: 0.5 * MIN_REVISIT,
                tentative_timeout: 1.5,
                confirmed_timeout: 6.0,
                init_speed_sigma: 250.0,
            },
        };
        Self {
            kind,
            motion,
            tracker: Tracker::new(cfg),
            sweep: TAU / 4.0,
            search_order: (0..AESA_SEARCH_CELLS).collect(),
            search_cursor: AESA_SEARCH_CELLS,
            search_budget: 0.0,
            search_marks: VecDeque::new(),
            load: 0.0,
            detections: VecDeque::new(),
            beams: VecDeque::new(),
            rng: Rng::new(seed),
            series: (0..TARGET_COUNT).map(|_| VecDeque::new()).collect(),
            raw_sq: 0.0,
            raw_n: 0,
            err_sq: 0.0,
            err_n: 0,
            missed: 0,
            upd_sq: 0.0,
            upd_n: 0,
        }
    }

    /// 참 위치를 잡음 섞인 [거리, 방위각, 고각]으로 측정한다.
    fn measure(&mut self, truth: &Vector3<f64>, t: f64) -> Vector3<f64> {
        let ideal = h(&Vector6::new(truth[0], truth[1], truth[2], 0.0, 0.0, 0.0));
        let z = Vector3::new(
            ideal[0] + self.rng.gauss(RANGE_SIGMA),
            wrap_angle(ideal[1] + self.rng.gauss(ANGLE_SIGMA)),
            ideal[2] + self.rng.gauss(ANGLE_SIGMA),
        );
        let raw = to_cartesian(&z);
        self.raw_sq += (raw - truth).norm_squared();
        self.raw_n += 1;
        self.detections.push_back(Detection { pos: raw, t });
        z
    }

    fn step(&mut self, targets: &[Target], t: f64, dt: f64) {
        match self.kind {
            RadarKind::Mechanical => self.search(targets, t, TAU / SCAN_PERIOD * dt),
            RadarKind::Aesa => {
                // 추적 빔을 먼저 보내고, 남은 시간만큼만 탐색을 진행한다.
                let looks = self.track_looks(targets, t);
                let used = (looks as f64 * TRACK_DWELL / dt).min(0.9);
                self.load += (used - self.load) * (dt / 2.0).min(1.0);
                self.search_cells(targets, t, dt * (1.0 - used));
            }
        }
        while self.search_marks.front().is_some_and(|m| t - m.1 > 0.4) {
            self.search_marks.pop_front();
        }
        self.tracker.prune(t, MAX_RANGE * 1.1);
        while self
            .detections
            .front()
            .is_some_and(|d| t - d.t > 2.0 * SCAN_PERIOD)
        {
            self.detections.pop_front();
        }
        while self.beams.front().is_some_and(|b| t - b.t > 0.5) {
            self.beams.pop_front();
        }
    }

    /// 탐색: 빔이 이번 틱에 스캔하고 지나간 방위각 구간에 있는 표적을 탐지한다.
    /// 측정값이 어느 표적의 것인지는 추적기에 알려 주지 않는다.
    fn search(&mut self, targets: &[Target], t: f64, sweep_step: f64) {
        let prev = self.sweep;
        self.sweep = wrap_angle(prev - sweep_step);
        for target in targets {
            let truth = target.pos;
            let crossed = (prev - truth[1].atan2(truth[0])).rem_euclid(TAU) < sweep_step;
            if crossed && truth.norm() < MAX_RANGE && self.rng.uniform() < SEARCH_PD {
                let z = self.measure(&truth, t);
                self.tracker.process(&z, t);
                self.score_update(&truth, t);
            }
        }
        // 클러터(오탐): 가끔 아무것도 없는 곳에서 측정값이 생긴다.
        if self.rng.uniform() < CLUTTER_PER_SCAN * sweep_step / TAU {
            let z = Vector3::new(
                self.rng.range(5_000.0, MAX_RANGE * 0.95),
                self.sweep,
                self.rng.range(2.0, 14.0) * DEG,
            );
            self.detections.push_back(Detection {
                pos: to_cartesian(&z),
                t,
            });
            self.tracker.process(&z, t);
        }
    }

    /// AESA 탐색: 안테나가 돌지 않고 빔만 전자적으로 옮긴다. 360°를 3° 칸으로 나누고,
    /// 프레임마다 칸의 순서를 새로 섞어 한 칸씩 본다. 한 프레임에 모든 칸을 한 번씩 보므로
    /// 탐색만 보면 기계식과 같은 4초 주기지만, 빔이 어느 방향으로 갈지는 정해져 있지 않다.
    fn search_cells(&mut self, targets: &[Target], t: f64, time: f64) {
        let width = TAU / AESA_SEARCH_CELLS as f64;
        self.search_budget += time;
        while self.search_budget >= AESA_SEARCH_DWELL {
            self.search_budget -= AESA_SEARCH_DWELL;
            if self.search_cursor >= AESA_SEARCH_CELLS {
                for i in (1..AESA_SEARCH_CELLS).rev() {
                    let j = ((self.rng.uniform() * (i + 1) as f64) as usize).min(i);
                    self.search_order.swap(i, j);
                }
                self.search_cursor = 0;
            }
            let cell = self.search_order[self.search_cursor];
            self.search_cursor += 1;
            let start = -TAU / 2.0 + cell as f64 * width;
            for target in targets {
                let truth = target.pos;
                let inside = (truth[1].atan2(truth[0]) - start).rem_euclid(TAU) < width;
                if inside && truth.norm() < MAX_RANGE && self.rng.uniform() < SEARCH_PD {
                    let z = self.measure(&truth, t);
                    self.tracker.process(&z, t);
                    self.score_update(&truth, t);
                }
            }
            if self.rng.uniform() < CLUTTER_PER_SCAN / AESA_SEARCH_CELLS as f64 {
                let z = Vector3::new(
                    self.rng.range(5_000.0, MAX_RANGE * 0.95),
                    wrap_angle(start + self.rng.uniform() * width),
                    self.rng.range(2.0, 14.0) * DEG,
                );
                self.detections.push_back(Detection {
                    pos: to_cartesian(&z),
                    t,
                });
                self.tracker.process(&z, t);
            }
            self.sweep = wrap_angle(start + width / 2.0);
            self.search_marks.push_back((self.sweep, t));
        }
    }

    /// AESA 추적 빔: 다시 볼 때가 된 트랙마다 예측 위치로 빔을 보낸다. 보낸 빔의 수를 돌려준다.
    fn track_looks(&mut self, targets: &[Target], t: f64) -> usize {
        let mut looks = 0;
        for i in 0..self.tracker.tracks.len() {
            let track = &self.tracker.tracks[i];
            let since_look = t - track.last_look;
            let due = match track.status {
                Status::Tentative => since_look >= CONFIRM_LOOK_INTERVAL,
                // 필터의 P가 "이제 꽤 불확실해졌다"고 말하면 다시 본다.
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
            // 빔은 필터가 예측한 위치를 향한다. 표적이 실제로 빔 안에 있어야 측정된다.
            let aim = track.position_at(t);
            let in_beam = targets
                .iter()
                .map(|g| g.pos)
                .filter(|p| (p.norm() - aim.norm()).abs() < 1_500.0)
                .map(|p| {
                    (
                        p,
                        (p.dot(&aim) / (p.norm() * aim.norm()))
                            .clamp(-1.0, 1.0)
                            .acos(),
                    )
                })
                .filter(|(_, angle)| *angle < TRACK_BEAM_HALF_WIDTH)
                .min_by(|a, b| a.1.total_cmp(&b.1));
            let mut hit = false;
            if let Some((truth, _)) = in_beam
                && self.rng.uniform() < TRACK_PD
            {
                let z = self.measure(&truth, t);
                hit = self.tracker.update_track(i, &z, t);
                self.score_update(&truth, t);
            }
            self.tracker.tracks[i].last_look = t;
            self.beams.push_back(Beam { aim, t, hit });
            looks += 1;
        }
        looks
    }

    /// 방금 측정한 표적의 확정 트랙이 이번에 갱신됐다면, 갱신 직후의 오차를 기록한다.
    fn score_update(&mut self, truth: &Vector3<f64>, t: f64) {
        if let Some(i) = self.matched(truth, t) {
            let track = &self.tracker.tracks[i];
            if track.last_update == t {
                self.upd_sq += (track.position_at(t) - truth).norm_squared();
                self.upd_n += 1;
            }
        }
    }

    /// 참 위치 `pos`에 해당하는 확정 트랙을 찾는다 (채점과 화면 표시용).
    fn matched(&self, pos: &Vector3<f64>, t: f64) -> Option<usize> {
        self.tracker
            .tracks
            .iter()
            .enumerate()
            .filter(|(_, k)| k.status == Status::Confirmed)
            .map(|(i, k)| (i, (k.position_at(t) - pos).norm()))
            .filter(|(_, d)| *d < MATCH_RADIUS)
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(i, _)| i)
    }

    fn sample(&mut self, targets: &[Target], t: f64) {
        for (slot, target) in targets.iter().enumerate() {
            if target.pos.norm() > MAX_RANGE {
                continue;
            }
            let sample = match self.matched(&target.pos, t) {
                Some(i) => {
                    let track = &self.tracker.tracks[i];
                    let err = (track.position_at(t) - target.pos).norm();
                    self.err_sq += err * err;
                    self.err_n += 1;
                    Sample {
                        t,
                        err: Some(err),
                        sigma: Some(track.sigma_at(t)),
                        updated: t - track.last_update < SAMPLE_INTERVAL,
                        turn_prob: track.filter.mode_probabilities().map(|mu| mu[1] + mu[2]),
                        truth_turning: target.turn_rate != 0.0,
                    }
                }
                None => {
                    self.missed += 1;
                    Sample {
                        t,
                        err: None,
                        sigma: None,
                        updated: false,
                        turn_prob: None,
                        truth_turning: target.turn_rate != 0.0,
                    }
                }
            };
            let series = &mut self.series[slot];
            series.push_back(sample);
            if series.len() > SERIES_LEN {
                series.pop_front();
            }
        }
    }

    pub fn stats(&self) -> Stats {
        let ratio = |sum: f64, n: u64| if n > 0 { sum / n as f64 } else { 0.0 };
        Stats {
            raw_rmse: ratio(self.raw_sq, self.raw_n).sqrt(),
            update_rmse: ratio(self.upd_sq, self.upd_n).sqrt(),
            track_rmse: ratio(self.err_sq, self.err_n).sqrt(),
            untracked_pct: 100.0 * ratio(self.missed as f64, self.err_n + self.missed),
            mean_interval: ratio(self.tracker.interval_sum, self.tracker.interval_count),
            mean_confirm: ratio(self.tracker.confirm_time_sum, self.tracker.confirm_count),
            load_pct: 100.0 * self.load,
        }
    }

    fn stats_json(&self) -> String {
        let st = self.stats();
        format!(
            "{{\"rawRmse\":{:.1},\"updRmse\":{:.1},\"trkRmse\":{:.1},\"untracked\":{:.1},\"interval\":{:.2},\"confirm\":{:.1},\"load\":{:.1}}}",
            st.raw_rmse,
            st.update_rmse,
            st.track_rmse,
            st.untracked_pct,
            st.mean_interval,
            st.mean_confirm,
            st.load_pct
        )
    }

    #[cfg(test)]
    pub fn confirmed_count(&self) -> usize {
        self.tracker
            .tracks
            .iter()
            .filter(|t| t.status == Status::Confirmed)
            .count()
    }

    fn json(&self, targets: &[Target], t: f64, sel: usize) -> String {
        let v3 = |p: &Vector3<f64>| format!("[{:.0},{:.0},{:.0}]", p[0], p[1], p[2]);
        let mut s = String::with_capacity(16_384);
        let _ = write!(
            s,
            "{{\"kind\":\"{}\",\"sweep\":{:.4},\"omega\":{:.4},\
             \"stats\":{},",
            if self.kind == RadarKind::Aesa {
                "aesa"
            } else {
                "mech"
            },
            self.sweep,
            // 화면이 다음 상태가 올 때까지 스윕을 이어 그리는 각속도. AESA는 돌지 않는다.
            if self.kind == RadarKind::Aesa {
                0.0
            } else {
                TAU / SCAN_PERIOD
            },
            self.stats_json()
        );
        let marks: Vec<String> = self
            .search_marks
            .iter()
            .map(|(az, at)| format!("[{az:.4},{:.2}]", t - at))
            .collect();
        let _ = write!(s, "\"search\":[{}],", marks.join(","));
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
                let hist: Vec<String> = k.history.iter().skip(k.history.len().saturating_sub(14)).map(v3).collect();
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
        let _ = write!(
            s,
            "\"detections\":[{}],\"beams\":[{}],\"tracks\":[{}],",
            dets.join(","),
            beams.join(","),
            tracks.join(",")
        );

        // 선택한 표적에 대한 상세: 마지막 갱신에서 필터 안에서 일어난 일과 60초 기록
        let selected = targets
            .get(sel)
            .and_then(|g| self.matched(&g.pos, t))
            .map(|i| &self.tracker.tracks[i]);
        let mu = selected
            .and_then(|k| k.filter.mode_probabilities())
            .map_or("null".to_string(), |m| {
                format!("[{:.3},{:.3},{:.3}]", m[0], m[1], m[2])
            });
        let (track_id, event, hist) = match selected {
            Some(k) => (
                k.id.to_string(),
                k.event.as_ref().map_or("null".to_string(), |e| {
                    format!(
                        "{{\"age\":{:.2},\"dt\":{:.2},\"meas\":{},\"pred\":{},\"post\":{},\
                         \"prevSigma\":{:.0},\"predSigma\":{:.0},\"postSigma\":{:.0},\"d2\":{:.2}}}",
                        t - e.t,
                        e.dt,
                        v3(&e.meas),
                        v3(&e.pred),
                        v3(&e.post),
                        e.prev_sigma,
                        e.pred_sigma,
                        e.post_sigma,
                        e.d2
                    )
                }),
                k.history.iter().map(v3).collect::<Vec<_>>().join(","),
            ),
            None => ("null".to_string(), "null".to_string(), String::new()),
        };
        let num = |v: Option<f64>| v.map_or("-1".to_string(), |x| format!("{x:.0}"));
        let series: Vec<String> = self
            .series
            .get(sel)
            .into_iter()
            .flatten()
            .map(|p| {
                format!(
                    "[{:.1},{},{},{},{},{}]",
                    t - p.t,
                    num(p.err),
                    num(p.sigma),
                    p.updated as u8,
                    num(p.turn_prob.map(|v| 100.0 * v)),
                    p.truth_turning as u8
                )
            })
            .collect();
        let _ = write!(
            s,
            "\"sel\":{{\"track\":{track_id},\"mu\":{mu},\"event\":{event},\"hist\":[{hist}],\"series\":[{}]}}}}",
            series.join(",")
        );
        s
    }
}

pub struct World {
    pub t: f64,
    targets: Vec<Target>,
    pub radars: Vec<Radar>,
    rng: Rng,
    next_sample: f64,
}

impl World {
    pub fn new(seed: u64) -> Self {
        let mut world = Self {
            t: 0.0,
            targets: Vec::new(),
            // 레이더 2종 × 필터 2종. 같은 종류의 레이더는 시드가 같아서,
            // 기계식 두 대는 완전히 같은 측정값을 받고 필터만 다르다.
            radars: vec![
                Radar::new(
                    RadarKind::Mechanical,
                    Motion::ConstantVelocity,
                    seed.wrapping_add(101),
                ),
                Radar::new(
                    RadarKind::Aesa,
                    Motion::ConstantVelocity,
                    seed.wrapping_add(202),
                ),
                Radar::new(RadarKind::Mechanical, Motion::Imm, seed.wrapping_add(101)),
                Radar::new(RadarKind::Aesa, Motion::Imm, seed.wrapping_add(202)),
            ],
            rng: Rng::new(seed),
            next_sample: 0.0,
        };
        for _ in 0..TARGET_COUNT {
            let start = world.rng.range(6_000.0, 34_000.0);
            let target = world.spawn(start);
            world.targets.push(target);
        }
        world
    }

    /// 레이더에서 `start_range` 떨어진 곳에, 중심 부근을 향해 날아가는 항공기를 만든다.
    fn spawn(&mut self, start_range: f64) -> Target {
        let t = self.t;
        let rng = &mut self.rng;
        let bearing = rng.range(0.0, TAU);
        let altitude = rng.range(2_500.0, 11_000.0);
        let pos = Vector3::new(
            start_range * bearing.cos(),
            start_range * bearing.sin(),
            altitude,
        );
        // 중심에서 4~18 km 떨어진 임의의 점을 향한다 (레이더 바로 위는 피한다).
        let (aim_r, aim_b) = (rng.range(4_000.0, 18_000.0), rng.range(0.0, TAU));
        let heading = (aim_r * aim_b.sin() - pos[1]).atan2(aim_r * aim_b.cos() - pos[0]);
        let speed = rng.range(140.0, 250.0);
        let climb = match rng.uniform() {
            u if u < 0.25 => rng.range(4.0, 12.0),
            u if u < 0.5 => -rng.range(4.0, 12.0),
            _ => 0.0,
        };
        Target {
            pos,
            vel: Vector3::new(speed * heading.cos(), speed * heading.sin(), climb),
            turn_rate: 0.0,
            next_maneuver: t + rng.range(10.0, 30.0),
        }
    }

    /// 시뮬레이션을 `dt`초 진행한다.
    pub fn step(&mut self, dt: f64) {
        self.t += dt;
        let t = self.t;

        // 표적 이동. 가끔 선회를 시작하거나 멈춘다 (최대 3°/s, 250 m/s에서 약 1.3 g).
        for i in 0..self.targets.len() {
            if t >= self.targets[i].next_maneuver {
                let turning = self.rng.uniform() < 0.5;
                let sign = if self.rng.uniform() < 0.5 { -1.0 } else { 1.0 };
                self.targets[i].turn_rate = if turning {
                    sign * self.rng.range(1.0, 3.0) * DEG
                } else {
                    0.0
                };
                self.targets[i].next_maneuver = t + self.rng.range(12.0, 30.0);
            }
            let target = &mut self.targets[i];
            let (sin, cos) = (target.turn_rate * dt).sin_cos();
            let (vx, vy) = (target.vel[0], target.vel[1]);
            target.vel[0] = vx * cos - vy * sin;
            target.vel[1] = vx * sin + vy * cos;
            target.pos += target.vel * dt;
            if !(1_500.0..12_000.0).contains(&target.pos[2]) {
                target.vel[2] = 0.0;
            }
            if target.pos.xy().norm() > MAX_RANGE * 1.03 {
                self.targets[i] = self.spawn(MAX_RANGE * 0.98);
                for radar in &mut self.radars {
                    radar.series[i].clear();
                }
            }
        }

        for radar in &mut self.radars {
            radar.step(&self.targets, t, dt);
        }
        if t >= self.next_sample {
            self.next_sample = t + SAMPLE_INTERVAL;
            for radar in &mut self.radars {
                radar.sample(&self.targets, t);
            }
        }
    }

    /// 비교 화면이 그릴 상태. `sel`은 상세를 볼 표적 번호. 길이 단위는 m, 각도는 rad.
    pub fn snapshot_json(&self, sel: usize, motion: Motion) -> String {
        let targets: Vec<String> = self
            .targets
            .iter()
            .map(|g| {
                format!(
                    "[{:.0},{:.0},{:.0},{:.1},{:.1},{:.1},{:.2}]",
                    g.pos[0],
                    g.pos[1],
                    g.pos[2],
                    g.vel[0],
                    g.vel[1],
                    g.vel[2],
                    g.turn_rate / DEG
                )
            })
            .collect();
        // 화면에는 고른 필터의 두 레이더만 보내고, 누적 통계는 네 조합 모두 보낸다.
        let radars: Vec<String> = self
            .radars
            .iter()
            .filter(|r| r.motion == motion)
            .map(|r| r.json(&self.targets, self.t, sel))
            .collect();
        let all_stats: Vec<String> = self.radars.iter().map(|r| r.stats_json()).collect();
        format!(
            "{{\"t\":{:.3},\"scan\":{SCAN_PERIOD},\"maxRange\":{MAX_RANGE},\"gate\":{},\"sel\":{sel},\"imm\":{},\"targets\":[{}],\"radars\":[{}],\"allStats\":[{}]}}",
            self.t,
            crate::tracker::GATE,
            motion == Motion::Imm,
            targets.join(","),
            radars.join(","),
            all_stats.join(",")
        )
    }

    /// 단일 레이더 화면(/classic)이 쓰는 예전 형식. 기계식 레이더의 상태를 보낸다.
    pub fn classic_json(&self) -> String {
        let radar = &self.radars[0];
        let (t, st) = (self.t, radar.stats());
        let targets: Vec<String> = self
            .targets
            .iter()
            .map(|g| {
                format!(
                    "[{:.0},{:.0},{:.0},{:.1},{:.1},{:.1}]",
                    g.pos[0], g.pos[1], g.pos[2], g.vel[0], g.vel[1], g.vel[2]
                )
            })
            .collect();
        let dets: Vec<String> = radar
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
        let tracks: Vec<String> = radar
            .tracker
            .tracks
            .iter()
            .map(|k| {
                let x = k.state_at(t);
                let hist: Vec<String> = k
                    .history
                    .iter()
                    .skip(k.history.len().saturating_sub(14))
                    .map(|p| format!("[{:.0},{:.0},{:.0}]", p[0], p[1], p[2]))
                    .collect();
                format!(
                    "{{\"id\":{},\"confirmed\":{},\"hits\":{},\"age\":{:.2},\"sigma\":{:.0},\"p\":[{:.0},{:.0},{:.0}],\"v\":[{:.1},{:.1},{:.1}],\"hist\":[{}]}}",
                    k.id,
                    k.status == Status::Confirmed,
                    k.hits,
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
        format!(
            "{{\"t\":{t:.3},\"sweep\":{:.4},\"omega\":{:.4},\"scan\":{SCAN_PERIOD},\"maxRange\":{MAX_RANGE},\
             \"rawRmse\":{:.1},\"estRmse\":{:.1},\"scored\":{},\"targets\":[{}],\"detections\":[{}],\"tracks\":[{}]}}",
            radar.sweep,
            TAU / SCAN_PERIOD,
            st.raw_rmse,
            st.track_rmse,
            radar.err_n,
            targets.join(","),
            dets.join(","),
            tracks.join(",")
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(seed: u64, seconds: f64) -> World {
        let mut world = World::new(seed);
        for _ in 0..(seconds / 0.05) as usize {
            world.step(0.05);
        }
        world
    }

    /// 두 레이더 모두 표적 대부분을 확정 트랙으로 잡고, 추적 오차가 일정 범위 안에 있다.
    /// (기계식은 선회하는 표적을 4초 간격으로만 보기 때문에, 추적 오차가 측정 오차보다 클 수도 있다.)
    #[test]
    fn both_radars_keep_tracks_on_most_targets() {
        let world = run(1, 300.0);
        for radar in &world.radars {
            let st = radar.stats();
            assert!(
                st.track_rmse < 2.5 * st.raw_rmse,
                "{:?}: {:.0} vs {:.0}",
                radar.kind,
                st.track_rmse,
                st.raw_rmse
            );
            assert!(
                st.untracked_pct < 15.0,
                "{:?}: {:.1}%",
                radar.kind,
                st.untracked_pct
            );
            let confirmed = radar.confirmed_count();
            assert!(
                (TARGET_COUNT - 2..=TARGET_COUNT + 2).contains(&confirmed),
                "{:?}: {confirmed}",
                radar.kind
            );
        }
        // 자주 갱신하는 AESA는 갱신 직후 오차가 측정 오차보다 작다.
        for aesa in [world.radars[1].stats(), world.radars[3].stats()] {
            assert!(aesa.update_rmse < aesa.raw_rmse);
        }
    }

    /// 같은 표적, 같은 측정 정밀도, 같은 필터인데도 AESA 쪽이 더 정확하고 더 빨리 확정한다.
    #[test]
    fn aesa_updates_more_often_and_tracks_better() {
        let world = run(3, 400.0);
        let (mech, aesa) = (world.radars[0].stats(), world.radars[1].stats());
        assert!(aesa.mean_interval < 0.5 * mech.mean_interval);
        assert!(aesa.track_rmse < mech.track_rmse);
        assert!(aesa.mean_confirm < mech.mean_confirm);
        assert!(aesa.load_pct < 50.0);
    }

    /// 같은 측정값을 받아도 IMM이 등속 EKF보다 갱신 사이 오차가 작다 (기계식 두 대는 측정값이 같다).
    #[test]
    fn imm_tracks_better_than_single_model() {
        let world = run(3, 600.0);
        let (single, imm) = (world.radars[0].stats(), world.radars[2].stats());
        assert_eq!(
            single.raw_rmse, imm.raw_rmse,
            "기계식 두 대는 같은 측정값을 받아야 한다"
        );
        assert!(
            imm.track_rmse < single.track_rmse,
            "IMM {:.0}, 등속 {:.0}",
            imm.track_rmse,
            single.track_rmse
        );
    }

    #[test]
    fn snapshot_is_valid_shape() {
        let world = run(2, 30.0);
        for json in [
            world.snapshot_json(0, Motion::ConstantVelocity),
            world.snapshot_json(3, Motion::Imm),
            world.classic_json(),
        ] {
            assert!(json.starts_with('{') && json.ends_with('}'));
            assert_eq!(json.matches('{').count(), json.matches('}').count());
            assert_eq!(json.matches('[').count(), json.matches(']').count());
        }
    }
}
