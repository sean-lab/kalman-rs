//! 필터가 스스로 계산한 불확실성이 실제와 맞는지 검증하는 도구.
//!
//! 필터는 매 스텝 잔차 y와 그 공분산 S를 계산한다. 모델(F, H)과 잡음(Q, R)이 실제와 맞다면
//! 정규화한 잔차 제곱 `NIS = yᵀ S⁻¹ y`는 자유도가 측정 차원 M인 카이제곱 분포를 따르고, 평균은 M이다.
//!
//! - NIS가 계속 M보다 크다: 필터가 자신을 과신한다. Q나 R이 실제보다 작다.
//! - NIS가 계속 M보다 작다: 필터가 지나치게 조심스럽다. Q나 R이 실제보다 크다.
//!
//! 참값이 필요 없다는 점이 중요하다. 실제 운용 중인 필터에서도 잔차만 보고 튜닝을 점검할 수 있다.

use nalgebra::{SMatrix, SVector};

/// 정규화 잔차 제곱 (Normalized Innovation Squared). S의 역행렬을 구할 수 없으면 None.
pub fn nis<const M: usize>(y: &SVector<f64, M>, s: &SMatrix<f64, M, M>) -> Option<f64> {
    Some((y.transpose() * s.try_inverse()? * y)[(0, 0)])
}

/// 표준 정규 분포의 분위수 (Acklam 근사, 상대 오차 약 1e-9).
fn normal_quantile(p: f64) -> f64 {
    const A: [f64; 6] = [
        -39.69683028665376,
        220.9460984245205,
        -275.9285104469687,
        138.357751867269,
        -30.66479806614716,
        2.506628277459239,
    ];
    const B: [f64; 5] = [
        -54.47609879822406,
        161.5858368580409,
        -155.6989798598866,
        66.80131188771972,
        -13.28068155288572,
    ];
    const C: [f64; 6] = [
        -0.007784894002430293,
        -0.3223964580411365,
        -2.400758277161838,
        -2.549732539343734,
        4.374664141464968,
        2.938163982698783,
    ];
    const D: [f64; 4] = [
        0.007784695709041462,
        0.3224671290700398,
        2.445134137142996,
        3.754408661907416,
    ];
    let tail = |q: f64| {
        (((((C[0] * q + C[1]) * q + C[2]) * q + C[3]) * q + C[4]) * q + C[5])
            / ((((D[0] * q + D[1]) * q + D[2]) * q + D[3]) * q + 1.0)
    };
    if p < 0.02425 {
        tail((-2.0 * p.ln()).sqrt())
    } else if p > 1.0 - 0.02425 {
        -tail((-2.0 * (1.0 - p).ln()).sqrt())
    } else {
        let q = p - 0.5;
        let r = q * q;
        (((((A[0] * r + A[1]) * r + A[2]) * r + A[3]) * r + A[4]) * r + A[5]) * q
            / (((((B[0] * r + B[1]) * r + B[2]) * r + B[3]) * r + B[4]) * r + 1.0)
    }
}

/// 자유도 `dof`인 카이제곱 분포의 분위수 (Wilson–Hilferty 근사).
///
/// 자유도가 10 이상이면 오차가 1% 미만이다. 자유도가 아주 작을 때는 부정확하므로,
/// NIS를 여러 스텝 평균한 뒤(자유도 = 스텝 수 × M) 쓰는 것을 전제로 한다.
pub fn chi_square_quantile(dof: f64, p: f64) -> f64 {
    let k = 2.0 / (9.0 * dof);
    dof * (1.0 - k + normal_quantile(p) * k.sqrt()).powi(3)
}

/// `window` 스텝의 평균 NIS가 들어 있어야 할 구간 (아래, 위).
///
/// 모델이 맞다면 평균 NIS는 확률 `confidence`(예: 0.95)로 이 구간 안에 있다.
/// 근거: NIS `window`개의 합은 자유도 `window × M`인 카이제곱 분포를 따른다.
pub fn mean_nis_bounds(measurement_dim: usize, window: usize, confidence: f64) -> (f64, f64) {
    let dof = (measurement_dim * window) as f64;
    let tail = (1.0 - confidence) / 2.0;
    (
        chi_square_quantile(dof, tail) / window as f64,
        chi_square_quantile(dof, 1.0 - tail) / window as f64,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Matrix2, Vector2};

    #[test]
    fn nis_is_squared_distance_in_units_of_s() {
        let s = Matrix2::new(4.0, 0.0, 0.0, 9.0);
        // 잔차가 각 축에서 정확히 1σ이면 NIS = 1 + 1
        assert!((nis(&Vector2::new(2.0, 3.0), &s).unwrap() - 2.0).abs() < 1e-12);
        assert!(nis(&Vector2::new(1.0, 1.0), &Matrix2::zeros()).is_none());
    }

    #[test]
    fn quantiles_match_published_tables() {
        assert!((normal_quantile(0.975) - 1.959964).abs() < 1e-5);
        // 카이제곱 분포표의 값: χ²(0.975; 20) = 34.170, χ²(0.025; 20) = 9.591, χ²(0.95; 100) = 124.342
        assert!((chi_square_quantile(20.0, 0.975) - 34.170).abs() < 0.1);
        assert!((chi_square_quantile(20.0, 0.025) - 9.591).abs() < 0.1);
        assert!((chi_square_quantile(100.0, 0.95) - 124.342).abs() < 0.1);
    }

    #[test]
    fn bounds_bracket_the_expected_mean() {
        let (lo, hi) = mean_nis_bounds(2, 30, 0.95);
        assert!(lo < 2.0 && 2.0 < hi);
        // 창이 길수록 구간이 좁아진다
        let (lo2, hi2) = mean_nis_bounds(2, 300, 0.95);
        assert!(hi2 - lo2 < hi - lo);
    }
}
