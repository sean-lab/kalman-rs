//! 칼만 레이더: 레이더 뒤에 칼만 추적기를 붙여 보는 데모.
//!
//! Rust가 시뮬레이션과 추적을 돌리고, 브라우저가 화면을 그린다.
//!
//! - `/`          기계식 레이더와 AESA 레이더 비교 (필터: 등속 EKF / IMM)
//! - `/intercept` 다가오는 표적을 기계식 레이더와 AESA 레이더가 탐지·추적하는 애니메이션
//! - `/cinematic` 접근 표적 장면 한 회를 3D 카메라 연출로 재생
//! - `/classic`   기계식 레이더 하나의 2D·3D 화면
//!
//! 실행: `cargo run -p radar_app --release` 후 브라우저에서 http://127.0.0.1:8080
//! 옵션: `--port 9000`, `--seed 7`
//!       `--report 900`            화면 없이 900초 돌리고 레이더 2종 × 필터 2종의 오차 출력
//!       `--report-intercept 200`  접근 표적 장면을 200회 돌리고 탐지·확정 거리 출력

use radar_app::{intercept, multi, sim};

use radar_app::filter::Motion;
use intercept::Scenario;
use sim::World;
use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

const INDEX_HTML: &str = include_str!("../static/index.html");
const COMPARE_HTML: &str = include_str!("../static/compare.html");
const CLASSIC_HTML: &str = include_str!("../static/classic.html");
const INTERCEPT_HTML: &str = include_str!("../static/intercept.html");
const MULTI_HTML: &str = include_str!("../static/multi.html");
const COMMON_JS: &str = include_str!("../static/common.js");
const SIM_JS: &str = include_str!("../static/sim.js");
const EXPLAIN_JS: &str = include_str!("../static/explain.js");
const CINEMATIC2_HTML: &str = include_str!("../static/cinematic2.html");
/// 시네마틱 2부(다중 표적)에 쓰는 회차의 시드
const TIMELINE2_SEED: u64 = 2031;
const CINEMATIC_HTML: &str = include_str!("../static/cinematic.html");
/// 시네마틱 화면이 재생하는 회차의 시드
const TIMELINE_SEED: u64 = 2031;
/// 시네마틱 1부에서 F-35가 합류해 AESA 탐색을 시작하는 표적 거리 [m]
const CINEMATIC_JOIN_RANGE: f64 = 140_000.0;
/// 시뮬레이션 틱 [s]
const TICK: f64 = 0.05;
/// 시작할 때 미리 돌려 두는 시간 [s]. 첫 화면부터 트랙이 잡혀 있도록 한다.
const WARMUP: f64 = 120.0;

/// 앱 전체 상태: 지상 레이더 비교 장면과 접근 표적 탐지 장면
struct App {
    world: World,
    intercept: Scenario,
    multi: multi::Scenario,
    timeline2: String,
    /// 시네마틱 화면이 재생할 한 회의 기록 (시작할 때 한 번 만든다)
    timeline: String,
}

fn arg_value(name: &str) -> Option<String> {
    let args: Vec<String> = std::env::args().collect();
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1).cloned())
}

/// `/assets/...` 요청을 assets 폴더의 파일로 응답한다 (3D 모델, three.js).
/// 폴더 밖으로 나가는 경로는 거절한다.
fn asset(path: &str) -> Option<(&'static str, Vec<u8>)> {
    if path
        .split('/')
        .any(|part| part == ".." || part.starts_with('.'))
    {
        return None;
    }
    let root = arg_value("--assets")
        .unwrap_or_else(|| concat!(env!("CARGO_MANIFEST_DIR"), "/assets").to_string());
    let content_type = match path.rsplit('.').next()? {
        "js" => "text/javascript",
        "gltf" | "json" => "application/json",
        "bin" => "application/octet-stream",
        "png" => "image/png",
        "jpg" | "jpeg" => "image/jpeg",
        "txt" => "text/plain; charset=utf-8",
        _ => return None,
    };
    std::fs::read(std::path::Path::new(&root).join(path))
        .ok()
        .map(|bytes| (content_type, bytes))
}

fn respond(mut stream: TcpStream, app: &Mutex<App>) -> std::io::Result<()> {
    let mut request_line = String::new();
    BufReader::new(&stream).read_line(&mut request_line)?;
    let path = request_line.split_whitespace().nth(1).unwrap_or("/");
    let (route, query) = path.split_once('?').unwrap_or((path, ""));
    let param = |key: &str| {
        query
            .split('&')
            .find_map(|kv| kv.strip_prefix(key)?.strip_prefix('='))
    };
    let html = |body: &str| {
        (
            "200 OK",
            "text/html; charset=utf-8",
            body.as_bytes().to_vec(),
        )
    };
    let json = |body: String| ("200 OK", "application/json", body.into_bytes());
    let not_found = || ("404 Not Found", "text/plain", b"not found".to_vec());

    let (status, content_type, body) = match route {
        "/" | "/index.html" => html(INDEX_HTML),
        "/compare" | "/compare.html" => html(COMPARE_HTML),
        "/classic" | "/classic.html" => html(CLASSIC_HTML),
        "/intercept" | "/intercept.html" => html(INTERCEPT_HTML),
        // 화면들이 함께 쓰는 스크립트. sim.js는 WebAssembly 묶음(pkg/)이 없으면 이 서버에 상태를 요청한다.
        "/common.js" => ("200 OK", "text/javascript; charset=utf-8", COMMON_JS.as_bytes().to_vec()),
        "/sim.js" => ("200 OK", "text/javascript; charset=utf-8", SIM_JS.as_bytes().to_vec()),
        "/explain.js" => ("200 OK", "text/javascript; charset=utf-8", EXPLAIN_JS.as_bytes().to_vec()),
        "/cinematic" => html(CINEMATIC_HTML),
        "/cinematic-data" => json(app.lock().expect("app lock").timeline.clone()),
        "/state" => {
            // /state?sel=3&filter=imm → 3번 표적의 상세를, IMM을 쓰는 두 레이더 기준으로 보낸다.
            let sel = param("sel").and_then(|v| v.parse().ok()).unwrap_or(0);
            let motion = if param("filter") == Some("imm") {
                Motion::Imm
            } else {
                Motion::ConstantVelocity
            };
            json(
                app.lock()
                    .expect("app lock")
                    .world
                    .snapshot_json(sel, motion),
            )
        }
        "/state-classic" => json(app.lock().expect("app lock").world.classic_json()),
        "/intercept-state" => {
            // ?speed=8 → 시간 배속 변경, ?restart=1 → 새 회 시작
            let mut app = app.lock().expect("app lock");
            if let Some(speed) = param("speed").and_then(|v| v.parse::<f64>().ok()) {
                app.intercept.speed = speed.clamp(1.0, 32.0);
            }
            if param("restart").is_some() {
                app.intercept.restart();
            }
            json(app.intercept.snapshot_json())
        }
        "/multi" | "/multi.html" => html(MULTI_HTML),
        "/cinematic2" => html(CINEMATIC2_HTML),
        "/cinematic2-data" => json(app.lock().expect("app lock").timeline2.clone()),
        "/multi-state" => {
            let mut app = app.lock().expect("app lock");
            if let Some(speed) = param("speed").and_then(|v| v.parse::<f64>().ok()) {
                app.multi.speed = speed.clamp(1.0, 32.0);
            }
            if param("restart").is_some() {
                app.multi.restart();
            }
            json(app.multi.snapshot_json())
        }
        "/favicon.ico" => ("204 No Content", "image/x-icon", Vec::new()),
        _ => match route.strip_prefix("/assets/").and_then(asset) {
            Some((content_type, bytes)) => ("200 OK", content_type, bytes),
            None => not_found(),
        },
    };
    write!(
        stream,
        "HTTP/1.1 {status}\r\nContent-Type: {content_type}\r\nContent-Length: {}\r\n\
         Cache-Control: no-store\r\nConnection: close\r\n\r\n",
        body.len()
    )?;
    stream.write_all(&body)
}

/// 화면 없이 지상 레이더 장면을 돌리고 네 조합의 오차를 출력한다.
fn report_comparison(seed: u64, seconds: f64) {
    let mut world = World::new(seed);
    for _ in 0..(seconds / TICK) as usize {
        world.step(TICK);
    }
    println!("시뮬레이션 {seconds:.0}초, 시드 {seed}");
    println!(
        "{:<26}{:>12}{:>12}{:>12}{:>12}",
        "", "기계식+등속", "AESA+등속", "기계식+IMM", "AESA+IMM"
    );
    let st: Vec<_> = world.radars.iter().map(|r| r.stats()).collect();
    let row = |name: &str, pick: &dyn Fn(&sim::Stats) -> f64, unit: &str| {
        let cells: String = st
            .iter()
            .map(|s| format!("{:>10.1} {unit:<2}", pick(s)))
            .collect();
        println!("{name:<22}{cells}");
    };
    row("측정 오차 RMSE", &|s| s.raw_rmse, "m");
    row("추적 오차 (갱신 순간)", &|s| s.update_rmse, "m");
    row("추적 오차 (연속)", &|s| s.track_rmse, "m");
    row("평균 갱신 간격", &|s| s.mean_interval, "s");
    row("확정까지 걸린 시간", &|s| s.mean_confirm, "s");
    row("미추적 시간 비율", &|s| s.untracked_pct, "%");
    row("추적 빔 시간 비율", &|s| s.load_pct, "%");
}

/// 화면 없이 접근 표적 장면을 여러 회 돌리고 탐지·확정 거리의 분포를 출력한다.
fn report_intercept(seed: u64, runs: usize) {
    let mut scenario = Scenario::new(seed);
    while scenario.outcomes.len() < runs {
        scenario.step(TICK);
        if scenario.finished() {
            scenario.restart();
        }
    }
    let km = |values: Vec<f64>| {
        let mut v = values;
        v.sort_by(f64::total_cmp);
        let at = |q: f64| v[((v.len() - 1) as f64 * q).round() as usize] / 1000.0;
        format!(
            "평균 {:6.1} km, 중앙값 {:6.1} km, 10~90% 구간 {:6.1}~{:.1} km",
            v.iter().sum::<f64>() / v.len() as f64 / 1000.0,
            at(0.5),
            at(0.1),
            at(0.9)
        )
    };
    println!("접근 표적 장면 {runs}회, 시드 {seed} (성능 수치는 설명용 가정값)");
    for (i, name) in ["기계식 (구형 F-16)", "AESA (F-35)"].iter().enumerate() {
        let first: Vec<f64> = scenario
            .outcomes
            .iter()
            .map(|o| o.first[i].unwrap_or(0.0))
            .collect();
        let confirm: Vec<f64> = scenario
            .outcomes
            .iter()
            .map(|o| o.confirm[i].unwrap_or(0.0))
            .collect();
        println!("{name}");
        println!("  첫 탐지 거리  : {}", km(first));
        println!("  트랙 확정 거리: {}", km(confirm));
    }
}

/// 화면 없이 다중 표적 장면을 여러 회 돌리고 레이더 세 대를 비교한다.
fn report_multi(seed: u64, runs: usize) {
    let outcomes = multi::run_many(seed, runs);
    let mean = |v: Vec<f64>| {
        if v.is_empty() {
            f64::NAN
        } else {
            v.iter().sum::<f64>() / v.len() as f64
        }
    };
    println!(
        "다중 표적 장면 {runs}회, 표적 {}대, 시드 {seed} (성능 수치는 설명용 가정값)",
        multi::TARGETS
    );
    println!(
        "{:<34}{:>14}{:>14}{:>14}",
        "", "기계식 TWS", "기계식 STT", "AESA"
    );
    let row = |name: &str, f: &dyn Fn(usize) -> String| {
        println!("{name:<30}{:>14}{:>14}{:>14}", f(0), f(1), f(2));
    };
    row("끝날 때 추적 중인 표적 수", &|i| {
        format!(
            "{:.2}",
            mean(
                outcomes
                    .iter()
                    .map(|o| o.tracked_at_end[i] as f64)
                    .collect()
            )
        )
    });
    row("평균 추적 표적 수 (회 전체)", &|i| {
        format!(
            "{:.2}",
            mean(outcomes.iter().map(|o| o.mean_tracked[i]).collect())
        )
    });
    row("네 대 모두 확정한 회의 비율", &|i| {
        format!(
            "{:.0}%",
            100.0
                * outcomes
                    .iter()
                    .filter(|o| o.all_confirmed_range[i].is_some())
                    .count() as f64
                / outcomes.len() as f64
        )
    });
    row("네 대 모두 확정했을 때의 거리", &|i| {
        let v: Vec<f64> = outcomes
            .iter()
            .filter_map(|o| o.all_confirmed_range[i])
            .collect();
        if v.is_empty() {
            "없음".to_string()
        } else {
            format!("{:.1} km", mean(v) / 1000.0)
        }
    });
    row("고정 표적의 추적 오차 (RMSE)", &|i| {
        format!(
            "{:.0} m",
            mean(outcomes.iter().filter_map(|o| o.primary_rmse[i]).collect())
        )
    });
    row("고정 표적의 갱신 간격", &|i| {
        format!(
            "{:.2} s",
            mean(
                outcomes
                    .iter()
                    .filter_map(|o| o.primary_interval[i])
                    .collect()
            )
        )
    });
    row("고정 표적을 추적한 회의 비율", &|i| {
        format!(
            "{:.0}%",
            100.0
                * outcomes
                    .iter()
                    .filter(|o| o.primary_rmse[i].is_some())
                    .count() as f64
                / outcomes.len() as f64
        )
    });
}

fn main() -> std::io::Result<()> {
    let seed = arg_value("--seed")
        .and_then(|s| s.parse().ok())
        .unwrap_or(2026);
    if let Some(seconds) = arg_value("--report").and_then(|s| s.parse::<f64>().ok()) {
        report_comparison(seed, seconds);
        return Ok(());
    }
    if let Some(n) = arg_value("--scan-timelines").and_then(|s| s.parse::<u64>().ok()) {
        for seed in seed..seed + n {
            let json = intercept::timeline_json(seed, Some(CINEMATIC_JOIN_RANGE));
            let marks = &json
                [json.find("\"join\"").unwrap_or(0)..json.find("\"detections\"").unwrap_or(0)];
            println!("{seed}: {marks}");
        }
        return Ok(());
    }
    if let Some(runs) = arg_value("--report-intercept").and_then(|s| s.parse::<usize>().ok()) {
        report_intercept(seed, runs.max(1));
        return Ok(());
    }

    if let Some(n) = arg_value("--scan-multi").and_then(|s| s.parse::<u64>().ok()) {
        for seed in seed..seed + n {
            println!("{seed}: {}", multi::timeline_summary(seed));
        }
        return Ok(());
    }
    if let Some(runs) = arg_value("--report-multi").and_then(|s| s.parse::<usize>().ok()) {
        report_multi(seed, runs.max(1));
        return Ok(());
    }

    let mut world = World::new(seed);
    for _ in 0..(WARMUP / TICK) as usize {
        world.step(TICK);
    }
    let timeline_seed = arg_value("--timeline-seed")
        .and_then(|s| s.parse().ok())
        .unwrap_or(TIMELINE_SEED);
    let app = Arc::new(Mutex::new(App {
        world,
        intercept: Scenario::new(seed),
        multi: multi::Scenario::new(seed),
        timeline2: multi::timeline_json(
            arg_value("--timeline2-seed")
                .and_then(|s| s.parse().ok())
                .unwrap_or(TIMELINE2_SEED),
        ),
        timeline: intercept::timeline_json(timeline_seed, Some(CINEMATIC_JOIN_RANGE)),
    }));

    // 시뮬레이션 스레드: 실제 시간에 맞춰 진행한다.
    {
        let app = Arc::clone(&app);
        thread::spawn(move || {
            let mut last = Instant::now();
            loop {
                // 화면이 매 프레임 상태를 받으므로 시뮬레이션도 60 Hz로 진행한다.
                thread::sleep(Duration::from_secs_f64(1.0 / 60.0));
                let elapsed = last.elapsed().as_secs_f64().min(0.5);
                last = Instant::now();
                let mut app = app.lock().expect("app lock");
                app.world.step(elapsed);
                app.intercept.advance(elapsed);
                app.multi.advance(elapsed);
            }
        });
    }

    let port: u16 = arg_value("--port")
        .and_then(|s| s.parse().ok())
        .unwrap_or(8080);
    let listener = TcpListener::bind(("127.0.0.1", port))?;
    println!("칼만 레이더 실행 중: http://127.0.0.1:{port}  (Ctrl+C로 종료)");
    println!("  /           기계식 vs AESA 비교");
    println!("  /intercept  접근 표적 탐지 애니메이션");
    println!("  /multi      표적 네 대: 기계식 TWS, 기계식 STT, AESA 비교");
    println!("  /cinematic2 시네마틱 2부: 표적 네 대");
    println!("  /cinematic  접근 표적 탐지의 시네마틱 재생");
    println!("  /classic    단일 레이더 2D·3D");
    for stream in listener.incoming().flatten() {
        let app = Arc::clone(&app);
        thread::spawn(move || {
            let _ = respond(stream, &app);
        });
    }
    Ok(())
}
