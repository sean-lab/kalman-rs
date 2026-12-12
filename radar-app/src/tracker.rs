//! 다중 표적 추적기: 표적마다 EKF를 하나씩 두고, 측정값을 가장 잘 맞는 트랙에 붙인다.
//!
//! 레이더 종류와 무관하다. 기계식이든 AESA든 "시각 t에 측정값 z가 들어왔다"만 알려 주면 된다.
//!
//! 1. 연관: 모든 트랙을 측정 시각까지 예측하고, 마할라노비스 거리²(yᵀ S⁻¹ y)가 가장 작은 트랙을 고른다.
//! 2. 게이트: 그 거리가 게이트보다 크면 어느 트랙의 것도 아니라고 본다.
//! 3. 갱신: 고른 트랙의 EKF를 예측 + 보정한다.
//! 4. 생성: 맞는 트랙이 없으면 새 임시 트랙을 만든다.
//! 5. 확정/삭제: 임시 트랙은 3번 맞으면 확정되고, 오래 갱신되지 않은 트랙은 지운다.

use crate::filter::{Filter, Motion};
use crate::model::to_cartesian;
use nalgebra::{Matrix3, Matrix6, Vector3, Vector6};
use std::collections::VecDeque;

/// 3자유도 카이제곱 분포의 99.9% 지점. 이보다 먼 측정값은 그 트랙의 것이 아니라고 본다.
pub const GATE: f64 = 16.27;
/// 임시 트랙이 확정되는 데 필요한 갱신 횟수
const CONFIRM_HITS: u32 = 3;
/// 화면에 남기는 궤적 꼬리 길이 (갱신 횟수)
const HISTORY: usize = 40;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    Tentative,
    Confirmed,
}

/// 레이더 종류에 따라 달라지는 추적기 설정.
#[derive(Debug, Clone)]
pub struct TrackerConfig {
    /// 측정 잡음 공분산 R
    pub r: Matrix3<f64>,
    /// 트랙마다 쓸 필터의 종류
    pub motion: Motion,
    /// 한 트랙을 다시 갱신하기까지의 최소 간격 [s]
    pub min_interval: f64,
    /// 임시 트랙이 이 시간 동안 갱신되지 않으면 지운다 [s]
    pub tentative_timeout: f64,
    /// 확정 트랙이 이 시간 동안 갱신되지 않으면 지운다 [s]
    pub confirmed_timeout: f64,
    /// 새 트랙의 수평 속도 초기 불확실성 [m/s]. 표적이 낼 수 있는 속도 범위에 맞춘다.
    pub init_speed_sigma: f64,
}

/// 마지막 갱신에서 필터 안에서 일어난 일. 처리 과정을 화면에 보여 주기 위한 기록이다.
#[derive(Debug, Clone)]
pub struct Event {
    pub t: f64,
    /// 직전 갱신 이후 흐른 시간 [s]
    pub dt: f64,
    /// 측정값 (직교좌표로 바꾼 것)
    pub meas: Vector3<f64>,
    /// 예측 위치 x̂⁻
    pub pred: Vector3<f64>,
    /// 직전 갱신 직후의 위치 σ → 예측 후 σ → 보정 후 σ [m]
    pub prev_sigma: f64,
    pub pred_sigma: f64,
    pub post_sigma: f64,
    /// 마할라노비스 거리²
    pub d2: f64,
    /// 보정된 위치 x̂
    pub post: Vector3<f64>,
}

pub struct Track {
    pub id: u32,
    pub filter: Filter,
    pub status: Status,
    pub hits: u32,
    pub created: f64,
    /// 마지막으로 측정값을 받은 시각 [s]
    pub last_update: f64,
    /// 마지막으로 추적 빔을 쏜 시각 [s] (AESA 전용, 측정 실패도 포함)
    pub last_look: f64,
    pub history: VecDeque<Vector3<f64>>,
    pub event: Option<Event>,
}

fn position_sigma(p: &Matrix6<f64>) -> f64 {
    (0..3).map(|i| p[(i, i)]).sum::<f64>().sqrt()
}

impl Track {
    /// 측정 없이 시각 `t`까지 예측한 필터 (원본은 건드리지 않는다).
    fn predicted(&self, t: f64) -> Filter {
        let mut filter = self.filter.clone();
        filter.predict((t - self.last_update).max(0.0));
        filter
    }

    /// 시각 `t`에서의 예측 상태
    pub fn state_at(&self, t: f64) -> Vector6<f64> {
        self.predicted(t).state()
    }

    pub fn position_at(&self, t: f64) -> Vector3<f64> {
        self.state_at(t).fixed_rows::<3>(0).into_owned()
    }

    /// 시각 `t`까지 측정 없이 예측만 했을 때의 위치 표준편차 [m].
    /// 갱신 직후 작아졌다가 시간이 흐르면 커진다. AESA는 이 값을 보고 다시 볼 시점을 정한다.
    pub fn sigma_at(&self, t: f64) -> f64 {
        position_sigma(&self.predicted(t).covariance())
    }
}

pub struct Tracker {
    pub tracks: Vec<Track>,
    pub cfg: TrackerConfig,
    next_id: u32,
    // 통계: 임시 → 확정에 걸린 시간, 확정 트랙의 갱신 간격
    pub confirm_time_sum: f64,
    pub confirm_count: u64,
    pub interval_sum: f64,
    pub interval_count: u64,
}

impl Tracker {
    pub fn new(cfg: TrackerConfig) -> Self {
        Self {
            tracks: Vec::new(),
            cfg,
            next_id: 1,
            confirm_time_sum: 0.0,
            confirm_count: 0,
            interval_sum: 0.0,
            interval_count: 0,
        }
    }

    /// 트랙 `i`를 시각 `t`까지 예측한 필터 복사본과, 측정값 `z`와의 마할라노비스 거리²를 돌려준다.
    fn predict_and_score(&self, i: usize, z: &Vector3<f64>, t: f64) -> Option<(Filter, f64)> {
        let predicted = self.tracks[i].predicted(t);
        let (y, s) = predicted.innovation(z);
        let d2 = (y.transpose() * s.try_inverse()? * y)[(0, 0)];
        Some((predicted, d2))
    }

    /// 예측된 필터를 측정값으로 보정해 트랙에 반영한다.
    fn commit(&mut self, i: usize, mut predicted: Filter, z: &Vector3<f64>, t: f64, d2: f64) {
        let pred = predicted.state().fixed_rows::<3>(0).into_owned();
        let pred_sigma = position_sigma(&predicted.covariance());
        if !predicted.update(z) {
            return;
        }
        let track = &mut self.tracks[i];
        let dt = t - track.last_update;
        let post = predicted.state().fixed_rows::<3>(0).into_owned();
        track.event = Some(Event {
            t,
            dt,
            meas: to_cartesian(z),
            pred,
            prev_sigma: position_sigma(&track.filter.covariance()),
            pred_sigma,
            post_sigma: position_sigma(&predicted.covariance()),
            d2,
            post,
        });
        track.filter = predicted;
        track.last_update = t;
        track.hits += 1;
        if track.status == Status::Confirmed {
            self.interval_sum += dt;
            self.interval_count += 1;
        } else if track.hits >= CONFIRM_HITS {
            track.status = Status::Confirmed;
            self.confirm_time_sum += t - track.created;
            self.confirm_count += 1;
        }
        track.history.push_back(post);
        if track.history.len() > HISTORY {
            track.history.pop_front();
        }
    }

    /// 탐색 중 얻은 측정값 `z` = [거리, 방위각, 고각]을 처리한다. 어느 표적의 것인지는 모른다.
    pub fn process(&mut self, z: &Vector3<f64>, t: f64) {
        let mut best: Option<(usize, f64, Filter)> = None;
        for i in 0..self.tracks.len() {
            if let Some((predicted, d2)) = self.predict_and_score(i, z, t)
                && d2 < GATE
                && best.as_ref().is_none_or(|(_, b, _)| d2 < *b)
            {
                best = Some((i, d2, predicted));
            }
        }
        match best {
            Some((i, d2, predicted)) => {
                // 방금 갱신된 트랙의 표적이 다시 잡힌 것이면 버린다 (중복 트랙을 만들지 않기 위해).
                if t - self.tracks[i].last_update >= self.cfg.min_interval {
                    self.commit(i, predicted, z, t, d2);
                }
            }
            None => self.spawn(z, t),
        }
    }

    /// 추적 빔으로 트랙 `i`를 직접 겨냥해 얻은 측정값을 처리한다 (AESA).
    /// 게이트를 통과해 갱신되면 true.
    pub fn update_track(&mut self, i: usize, z: &Vector3<f64>, t: f64) -> bool {
        match self.predict_and_score(i, z, t) {
            Some((predicted, d2)) if d2 < GATE => {
                self.commit(i, predicted, z, t, d2);
                true
            }
            _ => false,
        }
    }

    /// 새 임시 트랙: 위치는 측정값에서, 속도는 모르므로 0에 큰 불확실성을 준다.
    fn spawn(&mut self, z: &Vector3<f64>, t: f64) {
        let p = to_cartesian(z);
        let x0 = Vector6::new(p[0], p[1], p[2], 0.0, 0.0, 0.0);
        let p0 = Matrix6::from_diagonal(&Vector6::new(
            300f64.powi(2),
            300f64.powi(2),
            300f64.powi(2),
            self.cfg.init_speed_sigma.powi(2),
            self.cfg.init_speed_sigma.powi(2),
            30f64.powi(2),
        ));
        self.tracks.push(Track {
            id: self.next_id,
            filter: Filter::new(self.cfg.motion, x0, p0, self.cfg.r),
            status: Status::Tentative,
            hits: 1,
            created: t,
            last_update: t,
            last_look: t,
            history: VecDeque::from([p]),
            event: None,
        });
        self.next_id += 1;
    }

    /// 오래 갱신되지 않은 트랙, 탐지 거리를 벗어난 트랙, 같은 표적에 생긴 중복 트랙을 지운다.
    pub fn prune(&mut self, t: f64, max_range: f64) {
        let cfg = &self.cfg;
        self.tracks.retain(|track| {
            let limit = match track.status {
                Status::Tentative => cfg.tentative_timeout,
                Status::Confirmed => cfg.confirmed_timeout,
            };
            t - track.last_update < limit && track.position_at(t).norm() < max_range
        });
        // 위치와 속도가 거의 같은 두 트랙은 같은 표적이다. 나중에 생긴 쪽을 지운다.
        let states: Vec<Vector6<f64>> = self.tracks.iter().map(|k| k.state_at(t)).collect();
        let mut keep = vec![true; states.len()];
        for i in 0..states.len() {
            for j in (i + 1)..states.len() {
                let d = states[i] - states[j];
                if keep[i]
                    && d.fixed_rows::<3>(0).norm() < 300.0
                    && d.fixed_rows::<3>(3).norm() < 60.0
                {
                    keep[j] = false;
                }
            }
        }
        let mut flags = keep.into_iter();
        self.tracks.retain(|_| flags.next().unwrap_or(true));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{f_mat, h};

    fn tracker() -> Tracker {
        Tracker::new(TrackerConfig {
            r: Matrix3::from_diagonal(&Vector3::new(2500.0, 2.7e-5, 2.7e-5)),
            motion: Motion::ConstantVelocity,
            min_interval: 2.0,
            tentative_timeout: 10.0,
            confirmed_timeout: 18.0,
            init_speed_sigma: 250.0,
        })
    }

    /// 잡음 없는 등속 표적 둘을 넣으면 트랙 둘이 확정되고, 서로 섞이지 않는다.
    #[test]
    fn two_targets_become_two_confirmed_tracks() {
        let mut tr = tracker();
        let a0 = Vector6::new(20_000.0, 5_000.0, 8_000.0, -200.0, 0.0, 0.0);
        let b0 = Vector6::new(-10_000.0, -15_000.0, 3_000.0, 100.0, 150.0, 5.0);
        for k in 0..8 {
            let t = 4.0 * k as f64;
            tr.process(&h(&(f_mat(t) * a0)), t);
            tr.process(&h(&(f_mat(t + 1.0) * b0)), t + 1.0);
            tr.prune(t + 1.0, 60_000.0);
        }
        assert_eq!(tr.tracks.len(), 2);
        assert!(tr.tracks.iter().all(|t| t.status == Status::Confirmed));
        let v0 = tr.tracks[0].filter.state().fixed_rows::<3>(3).into_owned();
        assert!((v0 - Vector3::new(-200.0, 0.0, 0.0)).norm() < 5.0, "{v0}");
    }

    /// 한 번만 나타난 측정값(클러터)은 확정되지 못하고 사라진다.
    #[test]
    fn single_false_alarm_is_dropped() {
        let mut tr = tracker();
        tr.process(&Vector3::new(15_000.0, 1.0, 0.2), 0.0);
        assert_eq!(tr.tracks.len(), 1);
        assert_eq!(tr.tracks[0].status, Status::Tentative);
        tr.prune(11.0, 60_000.0);
        assert!(tr.tracks.is_empty());
    }

    /// 방금 갱신된 트랙 근처의 측정값은 새 트랙을 만들지 않는다.
    #[test]
    fn repeat_detection_does_not_duplicate() {
        let mut tr = tracker();
        let z = Vector3::new(15_000.0, 1.0, 0.2);
        tr.process(&z, 0.0);
        tr.process(&z, 0.1);
        assert_eq!(tr.tracks.len(), 1);
        assert_eq!(tr.tracks[0].hits, 1);
    }

    /// 갱신 간격이 짧을수록 다음 갱신 직전의 불확실성이 작다 (AESA가 유리한 이유).
    #[test]
    fn sigma_grows_with_time_since_update() {
        let mut tr = tracker();
        let x0 = Vector6::new(20_000.0, 5_000.0, 8_000.0, -200.0, 0.0, 0.0);
        for k in 0..6 {
            tr.process(&h(&(f_mat(4.0 * k as f64) * x0)), 4.0 * k as f64);
        }
        let track = &tr.tracks[0];
        let (s1, s4) = (track.sigma_at(21.0), track.sigma_at(24.0));
        assert!(track.sigma_at(20.0) < s1 && s1 < s4);
    }
}
