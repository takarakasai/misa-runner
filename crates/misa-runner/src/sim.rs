//! 動力学込みで歩容を確かめる。
//!
//! `dump` と同じ台本を、[`misa_plant_mujoco::MujocoPlant`] の上で回す。
//! `dump` が「指令がそのまま実現したら関節角はどうなるか」なのに対し、
//! こちらは**重力と接触の中で本当に立っていられるか**を見る。
//!
//! # これは 2 つ目の Plant 実装でもある
//!
//! 実装が 1 つしかないトレイトは、それが正しい継ぎ目か誰にも分からない。
//! ここで `SerialPlant` と同じ `exchange` を通して同じ制御則が回ることが、
//! 抽象の側の検証になっている。
//!
//! # 見られないもの
//!
//! RS485 の往復遅れ・バスのジッタ・モータの一次遅れ・受信断は再現されない。
//! **脱力も再現されない**（位置アクチュエータにはその概念が無いので、
//! `Idle` の軸はその場で保持される）。

use std::time::{Duration, Instant};

use std::io::Write as _;

use misa_core::Plant as _;
use misa_plant_mujoco::{MujocoPlant, SimOptions};

use crate::config::AppConfig;
use crate::controller::{Controller, State};
use crate::teleop::{GaitSelect, ModeRequest};
use misa_core::{Intent, Velocity};
use crate::viz;
use crate::Cli;

pub fn run(cfg: &AppConfig, cli: &Cli) -> Result<(), String> {
    // `--knee-style` はプロファイルの反転のやり方を上書きする（試験用）。
    let mut cfg_local = cfg.clone();
    if let Some(style) = cli.str("knee-style") {
        cfg_local.gait.knee_flip_style = crate::config::KneeFlipStyle::parse(style)
            .ok_or_else(|| format!("--knee-style {style:?} は stand / rest / trot のどれか"))?;
        if cfg_local.gait.knee_flip_style == crate::config::KneeFlipStyle::Rest && cfg_local.gait.knee_flip_rest_height_m.is_none() {
            return Err("--knee-style rest には gait.knee_flip_rest_height_m が要ります".into());
        }
    }
    let cfg = &cfg_local;
    let gait = match cli.str("gait").unwrap_or("trot") {
        "crawl" => GaitSelect::Crawl,
        "walk" => GaitSelect::Walk,
        "trot" => GaitSelect::Trot,
        other => return Err(format!("未知の歩容 {other:?}（crawl|walk|trot）")),
    };
    let vx = cli.f64("vx").unwrap_or(0.0);
    let vy = cli.f64("vy").unwrap_or(0.0);
    let wz = cli.f64("wz").unwrap_or(0.0);
    // 台本の胴体高さ（立ち高さからの差 [m]）。高さ変更が全歩容で効くかを見る用。
    // `--height-script "4:-0.04,7:0.03,10:0"` で時刻ごとに替える（歩容中の
    // 経過秒 : 差）。`--height-offset` は最初から一定。
    let height_offset = cli.f64("height-offset").unwrap_or(0.0);
    let height_script: Vec<(f64, f64)> = match cli.str("height-script") {
        None => Vec::new(),
        Some(text) => {
            let mut v = Vec::new();
            for item in text.split(',') {
                let (at, off) = item
                    .split_once(':')
                    .ok_or_else(|| format!("--height-script の項 {item:?} は 秒:差 の形で"))?;
                let at: f64 = at.trim().parse().map_err(|e| format!("--height-script の秒 {at:?}: {e}"))?;
                let off: f64 = off.trim().parse().map_err(|e| format!("--height-script の差 {off:?}: {e}"))?;
                v.push((at, off));
            }
            v.sort_by(|a, b| a.0.total_cmp(&b.0));
            v
        }
    };
    // `--wbc-script "4:position,8:torque,12:off"` — 歩容中の経過秒で WBC の出力を
    // 替える台本。切り替えの連続性（跳ばないか）を実機なしで見る用。
    // `--vx-script "0:0.12,6:0"` — 歩容中の経過秒で前進速度を替える。**止まる
    // ときの跳びを見る**のに要る（`--vx` は一定値しか出せない）。
    let vx_script: Vec<(f64, f64)> = match cli.str("vx-script") {
        None => Vec::new(),
        Some(spec) => {
            let mut v = Vec::new();
            for item in spec.split(',').filter(|s| !s.trim().is_empty()) {
                let (at, val) = item
                    .split_once(':')
                    .ok_or_else(|| format!("--vx-script の項 {item:?} は 秒:速度 の形で"))?;
                let at: f64 = at.trim().parse().map_err(|e| format!("--vx-script の秒 {at:?}: {e}"))?;
                let val: f64 = val.trim().parse().map_err(|e| format!("--vx-script の速度 {val:?}: {e}"))?;
                v.push((at, val));
            }
            v.sort_by(|a, b| a.0.total_cmp(&b.0));
            v
        }
    };
    // `--knee-script "5:>>,12:<<"` — 歩容中の経過秒で膝の向きを替える（立って
    // 止まっているときだけ効く。歩いていれば警告して無視される）。
    let knee_script: Vec<(f64, misa_core::KneePatternRequest)> = match cli.str("knee-script") {
        None => Vec::new(),
        Some(spec) => {
            let mut v = Vec::new();
            for item in spec.split(',').filter(|s| !s.trim().is_empty()) {
                let (at, pat) = item
                    .split_once(':')
                    .ok_or_else(|| format!("--knee-script の項 {item:?} は 秒:<<|<>|><|>> の形で"))?;
                let at: f64 = at.trim().parse().map_err(|e| format!("--knee-script の秒 {at:?}: {e}"))?;
                let req = misa_core::KneePatternRequest::parse(pat)
                    .ok_or_else(|| format!("--knee-script の向き {pat:?}（<<|<>|><|>>）"))?;
                v.push((at, req));
            }
            v.sort_by(|a, b| a.0.total_cmp(&b.0));
            v
        }
    };
    let wbc_script: Vec<(f64, misa_core::WbcRequest)> = match cli.str("wbc-script") {
        None => Vec::new(),
        Some(text) => {
            let mut v = Vec::new();
            for item in text.split(',') {
                let (at, what) = item
                    .split_once(':')
                    .ok_or_else(|| format!("--wbc-script の項 {item:?} は 秒:off|position|torque の形で"))?;
                let at: f64 = at.trim().parse().map_err(|e| format!("--wbc-script の秒 {at:?}: {e}"))?;
                let req = match what.trim() {
                    "off" => misa_core::WbcRequest::Off,
                    "position" => misa_core::WbcRequest::Position,
                    "torque" => misa_core::WbcRequest::Torque,
                    other => return Err(format!("--wbc-script の出力 {other:?}（off|position|torque）")),
                };
                v.push((at, req));
            }
            v.sort_by(|a, b| a.0.total_cmp(&b.0));
            v
        }
    };
    let mut active_since: Option<f64> = None;
    let seconds = cli.f64("secs").unwrap_or(6.0);
    let every = cli.usize("every").unwrap_or(200).max(1);
    let viz_cfg = crate::viz_config(cli);
    // **可視化するなら実時間で流す。** 全力で回すと 10 秒ぶんが 1 秒で
    // 終わって、目でも手でも追えない。操縦するときも同じ。
    let realtime = cli.flag("realtime")
        || viz_cfg.enabled
        || matches!(cli.str("pilot"), Some("sbus") | Some("ros2") | Some("keys"));

    // **Pilot を先に開く。** 受信機が無いのにモデルを読んでから落ちると、
    // 待たされたうえで原因が最後に出る。
    // **台本もプロポも同じ Pilot。** どちらから入っても制御則は同じ経路を
    // 通るので、プロポの解釈（チャンネル・不感帯・エクスポ）を実機を
    // 壊さずに確かめられる。
    // **歩容パラメータの上書き。** 与えなかった項目はプロファイルのまま。
    // キーボード（`--pilot keys`）で触るのと同じ経路を通るので、台本で
    // 詰めた値をそのままプロファイルへ書き戻せる。
    let tune = misa_core::GaitTune {
        cycle_period_s: cli.f64("cycle"),
        swing_height_m: cli.f64("swing"),
        step_length_m: cli.f64("step-length"),
        duty_factor: cli.f64("duty"),
    }
    .clamped_to(cfg.gait.tune_cycle_max_s());
    // **途中で替える。** 歩きながら替えても跳ねないかを見るため。
    let tune_at = cli.f64("tune-at");

    let mut pilot: Box<dyn misa_core::Pilot> = match cli.str("pilot").unwrap_or("script") {
        "script" => Box::new({
            let mut p = crate::pilot::ScriptPilot::new(Intent {
            // `--hold-start` は初期姿勢（control.start_pose）で止めたまま回す。
            // 姿勢の見た目や接触（どこが床に着くか）を描いて確かめる用。
            mode: if cli.flag("hold-start") { ModeRequest::Stand } else { ModeRequest::Walk },
            gait,
            aux_rad: vec![None],
            link_ok: true,
            // 胴体の傾きを打ち消すようにヘッド軸を動かす。ヘッド軸を持た
            // ない機体（namiashi2 は車輪 4 軸だけ）では立てても何も起きない。
            stabilize_head: cli.flag("chicken"),
            // **その場に留まる**（`--hold`）。歩容へ入った時点の推定位置を
            // 目標にして、押されたら戻る。試験用。
            hold_position: cli.flag("hold"),
            // 胴体を傾けたまま歩く。**足は接地したまま胴体だけ回る**ので、
            // チキンヘッドが効いているかはここを振ると見える。
            // `gait.body_attitude_max_rad` が 0 なら効かない（既定）。
            body_attitude_rad: [
                cli.f64("tilt-roll").unwrap_or(0.0),
                cli.f64("tilt-pitch").unwrap_or(0.0),
                cli.f64("tilt-yaw").unwrap_or(0.0),
            ],
            // 台本は最初から入れる（`--tune-at` があるときは後で入る）。
            gait_tune: if tune_at.is_some() {
                misa_core::GaitTune::default()
            } else {
                tune
            },
            ..Intent::default()
            });
            if let Some(at) = tune_at {
                p.tune_at(at, tune);
                println!("{at:.1} s で歩容パラメータを替えます");
            }
            p
        }),
        // **キーボード。** MuJoCo を見ながら手で動かす用。押しっぱなしは
        // 端末から取れないので、押すたびに 1 段ずつ足す形になっている。
        "keys" => Box::new(crate::pilot_keys::KeyPilot::open(cfg, gait)?),
        "sbus" => {
            // 受信機だけ開く。脚バスも IMU も MuJoCo の側にある。
            let map = misa_hal::ch348::PortMap::discover().map_err(|e| e.to_string())?;
            let p = crate::pilot::SbusPilot::connect_with(cfg, &map, false)?;
            println!("プロポから操縦します（CH5 が脱力位置で待機）");
            Box::new(p)
        }
        #[cfg(feature = "ros2")]
        "ros2" => {
            let p = crate::pilot_ros2::Ros2Pilot::connect(cfg)?;
            println!("ROS 2 から操縦します（cmd_vel + サービス 5 本。既定は脱力）");
            Box::new(p)
        }
        other => {
            return Err(format!(
                "未知の pilot {other:?}（script|keys|sbus{}）",
                if cfg!(feature = "ros2") { "|ros2" } else { "" }
            ))
        }
    };
    let scripted = cli.str("pilot").unwrap_or("script") == "script";
    let odom_only = cli.flag("odom-only");
    // プロポと ROS は操縦者が止めるまで回す。台本は --secs で切る。
    let interactive = !scripted;

    let robot = crate::robot::load_from_config(cfg)?;
    // `--push` で外力をかける先。**`robot` は後でコントローラへ渡すので先に控える。**
    let root_link = robot.root_link.clone();
    // **当たり判定のメッシュが欠けたまま動力学を回さない。** 落ちたメッシュ
    // のリンクは何にも当たらなくなるので、結果は「うまく動いている」ように
    // 見えてしまう。namiashi2 でこれに引っかかった (2026-09-02)。
    if !robot.bad_meshes.is_empty() {
        return Err(format!(
            "当たり判定のメッシュを {} 件読めません。**このまま回すと当たり判定の\
             無いリンクができて、衝突しないぶん動いて見えてしまいます。**\n  {}",
            robot.bad_meshes.len(),
            robot.bad_meshes.join("\n  ")
        ));
    }
    let model_limits = robot.limits.clone();
    let model_rates = robot.rate_limits.clone();
    let model_efforts = robot.effort_limits.clone();
    let layout = crate::snapshot::axis_layout(cfg)?;
    let dt = 1.0 / cfg.control.rate_hz;

    // **物理の初期姿勢は伏せ姿勢。** 実機は電源投入時にそこにいるので、
    // 立ち上がりの軌道を同じ始点から見るため。
    let crouch = crate::robot::rest_pose(cfg, &robot);
    let home: Vec<(String, f64)> = layout
        .table
        .axes()
        .iter()
        .enumerate()
        .filter_map(|(i, a)| {
            let leg = i / 3;
            let k = i % 3;
            // 脚だけ。補助軸（腕・車輪）の初期姿勢はモデルの既定に任せる。
            (i < crate::snapshot::AxisLayout::LEG_AXES).then(|| (a.name.clone(), crouch.legs[leg][k]))
        })
        .collect();

    // `--kp 500` は全関節、`--kp 2000,2000,500` は hip / thigh / calf 別（`--kv` も同じ）。
    let parse_gain = |key: &str, default: f64| -> Result<(f64, Option<[f64; 3]>), String> {
        match cli.str(key) {
            None => Ok((default, None)),
            Some(s) if s.contains(',') => {
                let v: Vec<f64> = s
                    .split(',')
                    .map(|x| x.trim().parse::<f64>().map_err(|e| format!("--{key} {s:?}: {e}")))
                    .collect::<Result<_, _>>()?;
                if v.len() != 3 {
                    return Err(format!("--{key} は 1 つの値か hip,thigh,calf の 3 つ"));
                }
                Ok((v[0], Some([v[0], v[1], v[2]])))
            }
            Some(s) => Ok((s.trim().parse::<f64>().map_err(|e| format!("--{key} {s:?}: {e}"))?, None)),
        }
    };
    let (kp, kp_kind) = parse_gain("kp", 60.0)?;
    let (kv, kv_kind) = parse_gain("kv", 1.0)?;
    let kp_kv = (kp, kv, kp_kind, kv_kind);
    let opts = SimOptions {
        misa_path: cfg.control.model.clone(),
        control_period_s: dt,
        actuator_kp: kp_kv.0,
        actuator_kv: kp_kv.1,
        actuator_kp_by_kind: kp_kv.2,
        actuator_kv_by_kind: kp_kv.3,
        // **QP の上限とアクチュエータの上限を揃える。** 揃えないと、QP は
        // 出ないトルクを当てにした解を出す。
        torque_scale: cfg.wbc.torque_scale,
        // **速度制御のゲインは位置制御のものと別。** 詳しくは
        // `SimOptions::velocity_kv`。
        velocity_kv: cli.f64("kv-velocity").unwrap_or(20.0),
        base_height_m: cli.f64("base-height").unwrap_or(0.20),
        timestep_s: cli.f64("timestep"),
        impratio: cli.f64("impratio"),
        cone: cli.str("cone").map(str::to_string),
        contact_threshold_n: cfg.wbc.contact_force_threshold_n,
        friction: cli.f64("friction").map(|f| [f, 0.005, 0.0001]),
        home,
        root_link: robot.root_link.clone(),
        ..SimOptions::default()
    };
    let mut plant = MujocoPlant::new(layout.table.clone(), &opts)?;

    // **絵を PNG で落とす。** articara の GUI（--viz）は関節角だけで、
    // 接地も地面も出ない。動画にするならこちら。
    #[cfg(feature = "render")]
    let mut video = match cli.str("video") {
        Some(dir) => {
            plant.start_recording(&misa_plant_mujoco::RenderOptions {
                outdir: dir.to_string(),
                // **既定は 640x480。** MuJoCo のオフスクリーンバッファの既定が
                // これで、超えると描かれた領域だけが左上に寄って黒帯が出る。
                // 大きくするならモデルの <visual><global offwidth/offheight>
                // が要るが、articara のエクスポータはそれを出していない。
                width: cli.usize("width").unwrap_or(640) as u32,
                height: cli.usize("height").unwrap_or(480) as u32,
                azimuth: cli.f64("cam-az").unwrap_or(120.0),
                elevation: cli.f64("cam-el").unwrap_or(-12.0),
                // **機体の大きさで変える。** namiashi2 は namiashi より大きい。
                distance: cli.f64("cam-dist").unwrap_or(1.6),
                look_z: cli.f64("cam-z").unwrap_or(0.22),
                look_xy: [cli.f64("cam-x").unwrap_or(0.0), cli.f64("cam-y").unwrap_or(0.0)],
                fixed: cli.flag("cam-fixed"),
            })?;
            println!("MuJoCo の絵を {dir} へ {} fps で落とします", cli.f64("fps").unwrap_or(30.0));
            Some(cli.f64("fps").unwrap_or(30.0))
        }
        None => None,
    };
    #[cfg(not(feature = "render"))]
    let video: Option<f64> = match cli.str("video") {
        Some(_) => return Err("このビルドには render が入っていません（--features render）".into()),
        None => None,
    };
    let mut next_frame_at = 0.0_f64;

    // **シムでは補助軸もこちらの指令で動く。** 実機の namiashi は腕が
    // 受信機直結で駆動できないが、MuJoCo の中では動かせるので、
    // チキンヘッドの検証はここでしかできない。
    let head_driven = layout
        .head
        .is_some_and(|id| plant.capabilities().driven.get(id.index()) == Some(&true));
    // 設定で無効でも組み立てておく（キーの `o` で実行中に有効化できる）。
    let mut wbc = match crate::wbc::WbcRunner::new(&robot, &cfg.wbc)? {
        Some(w) => Some(w),
        None => crate::wbc::WbcRunner::new_dormant(&robot, &cfg.wbc),
    };
    let mut estimator = crate::estimator::BodyEstimator::with_passive_scale(&robot, cfg.gait.estimator, cfg.gait.contact_passive_scale)
        .with_filters(cfg.gait.imu_gyro_lpf_hz, cfg.gait.estimator_velocity_lpf_hz);
    // 開ループの重力補償（`[control] gravity_feedforward`）に使う体重。WBC と同じ
    // 出どころ（モデルの慣性の和。根リンクは `Robot::load` が補っている）。
    let weight_n = robot.model.inertias.iter().map(|i| i.mass).sum::<f64>() * 9.81;
    let mut com_report = crate::estimator::ComReport::default();
    // 立って止まっている間の重心のずれ（実測 − モデル）の一次遅れ（1 s）。反転の前置に渡す。
    let mut standing_off: Option<(nalgebra::Vector2<f64>, f64)> = None;
    // MIT ゲインの切り替え（膝の反転中だけ `mit_gains_knee_flip`）。0〜1 のランプ。
    let mut gain_blend = 0.0f64;
    // 膝の反転中の胴体の傾き（roll / pitch の最大）と、そのときのゲイン。
    let mut flip_tilt_max = [0.0f64; 2];
    let mut flip_ticks = 0usize;
    let mut controller = Controller::with_arm(robot, cfg.clone(), head_driven);
    // **可動域は `dump` と同じ表で、同じ関数で見る。**
    //
    // ここを入れる前は `sim` だけが素通りしていた。可動域を破る膝の向きを
    // 設定に入れたまま掃引して、「速く前へ進む」設定として選んでしまった
    // ことがある (2026-09-01)。実際には後脚の膝が可動域に当たって脚の
    // 長さが変わっていただけで、歩行ではなかった。**動力学が付くと
    // それらしく動いてしまうぶん、シムのほうが誤魔化されやすい。**
    let limits = crate::snapshot::safety_config(cfg, &layout, &model_limits, &model_rates, &model_efforts, dt, 5.0);
    let mut violations: Vec<String> = Vec::new();
    let mut shadow_gate = misa_core::SafetyGate::new(limits.clone());
    // `--gate` で実機と同じゲートを指令そのものに掛ける。
    let use_gate = cli.flag("safety-gate");
    let mut gate = misa_core::SafetyGate::new(limits.clone());
    let mut gate_torque = 0usize;
    let mut gate_torque_rate = 0usize;
    let mut gate_recovery = 0usize;
    let recorder = match cli.str("record") {
        Some(path) => {
            let header = misa_core::record::Header {
                format_version: misa_core::record::FORMAT_VERSION,
                robot: cfg.name.clone(),
                axes: layout.table.axes().iter().map(|a| a.name.clone()).collect(),
                rate_hz: cfg.control.rate_hz,
            };
            println!("毎周期を {path} に記録します");
            Some(crate::record::Recorder::create(path, &header)?)
        }
        None => None,
    };


    let mut obs = misa_core::Observation::empty(layout.table.len(), 4);
    plant.exchange(&misa_core::Command::idle(layout.table.len()), &mut obs)?;

    let mut clear_max = [f64::NEG_INFINITY; 4];
    let mut clear_min = [f64::INFINITY; 4];
    let mut foot_prev: [Option<[f64; 3]>; 4] = [None; 4];
    let mut slip_sum = [0.0f64; 4];
    let mut slip_n = [0usize; 4];
    // 符号付き（出発時の前方向へ射影）。**正なら足が進行方向へ流れている**
    // （胴体が運動学より速く進み、脚オドメトリはそのぶん遅く読む）。
    let mut slip_fwd_sum = [0.0f64; 4];
    let mut yaw_prev = 0.0f64;
    let mut yaw_total = 0.0f64;
    let mut track_sum = vec![0.0f64; layout.table.len()];
    let mut track_max = vec![0.0f64; layout.table.len()];
    let mut track_n = 0usize;
    // **推定器が見ている速度と真の速度。** 歩容中の推定速度（世界座標）を
    // 積分した前後距離と、真の胴体位置の差分を並べる。両者がずれていれば、
    // MPC / WBC はそのぶん盲目で、指令通りに走れない理由がここにある。
    let mut est_dist_world = [0.0f64; 2];
    let est_every = std::env::var("MISA_EST_TRACE")
        .ok()
        .and_then(|v| v.parse::<usize>().ok())
        .filter(|e| *e > 0);
    // `--csv PATH`: 毎周期の「目標速度と実速度」。目標と実測を重ねて描くため。
    let mut csv = cli.str("csv").map(|path| {
        let mut w = std::io::BufWriter::new(
            std::fs::File::create(path).unwrap_or_else(|e| panic!("{path} を作れません: {e}")),
        );
        let _ = writeln!(w, "t,vx_req,vy_req,wz_req,vx_cmd,vy_cmd,wz_cmd,vx_true,vy_true,wz_true,vx_est,vy_est,z,roll,pitch,yaw,x_world,y_world,widen,hold_x,hold_y,hold_yaw");
        w
    });
    // `--push "t,dur,fx,fy,fz"`: 胴体を世界座標で押す（外乱応答）。
    let push: Option<(f64, f64, [f64; 3])> = match cli.str("push") {
        Some(spec) => {
            let v: Vec<f64> = spec
                .split(',')
                .map(|x| x.trim().parse::<f64>())
                .collect::<Result<_, _>>()
                .map_err(|e| format!("--push {spec:?}: {e}（t,dur,fx,fy,fz）"))?;
            if v.len() != 5 {
                return Err(format!("--push は t,dur,fx,fy,fz の 5 つ（{spec:?}）"));
            }
            Some((v[0], v[1], [v[2], v[3], v[4]]))
        }
        None => None,
    };
    let mut pushed = false;
    // 外乱のあいだと直後の姿勢。**倒れなくても「どれだけ持っていかれたか」**。
    let mut push_roll_max = 0.0f64;
    let mut push_pitch_max = 0.0f64;
    let mut push_dev_max = 0.0f64;
    let mut push_origin: Option<[f64; 3]> = None;
    // **流されるのは減点ではない。** 見るのは「転ばないこと」と「姿勢」。
    // 押し終わってからの傾きの戻り方を 1 s / 3 s で拾う。
    let mut push_tilt_at: [Option<f64>; 2] = [None; 2];
    let mut active_ticks = 0usize;
    let mut q_prev_fl_thigh = 0.0f64;
    let mut active_start: Option<[f64; 3]> = None;
    let mut active_end: [f64; 3] = [0.0; 3];
    // **計画の立脚と実測の接地のずれ。** `plan_stance_no_contact` は計画が
    // 立脚なのに 5 N 乗っていない周期（遅い着地・早い離地）、
    // `contact_in_swing` は計画が遊脚なのに乗っている周期（早い着地・遅い離地）。
    let mut plan_stance_no_contact = [0usize; 4];
    let mut contact_in_swing = [0usize; 4];
    // **目標角がどれだけ速く動いたか**（安全ゲートに入る前の生の指令）。
    // 「指令が飛んだ」は追従誤差では見えない（機体は素直に追う）ので別に測る。
    let mut tgt_rate_max = [0.0f64; 12];
    let mut tgt_rate_at = [0.0f64; 12];
    let mut prev_targets: Option<crate::jointvec::JointVec> = None;
    // 前置トルクの接地の重み（脚ごと 0〜1、鈍らせたもの）。
    let mut contact_share = [0.0f64; 4];
    // 前置トルク全体の入り具合（脱力 → 通電で鈍らせる）。
    let mut ff_engage = 0.0f64;
    // 前置トルクの段差。**目標角が滑らかでも τ_ff が階段状に入れば機体は跳ねる。**
    let mut tau_step_max = [0.0f64; 12];
    let mut tau_step_at = [0.0f64; 12];
    let mut prev_tau = [0.0f64; 12];
    // WBC の解を検算で捨てた周期（`wbc.solution_check`）。**1 周期だけなら
    // 想定内**（拘束集合が変わった瞬間）だが、続くなら設定かモデルが疑わしい。
    // 電流とパワー（`wbc.torque_constant_nm_per_a` があるときだけ）。
    // **機械出力は τ·ω の絶対値の和。** 回生を差し引かないのは、電源から見て
    // 引く側の最悪を知りたいため。
    let mut cur_sum_sq = [0.0f64; 3];
    let mut cur_max = [0.0f64; 3];
    let mut cur_n = 0usize;
    let mut bus_mech_sum = 0.0f64;
    let mut bus_mech_max = 0.0f64;
    let mut amp_sum_max = 0.0f64;
    let mut wbc_ticks = 0usize;
    let mut wbc_rejected = 0usize;
    // **着地の衝撃。** 接地が false → true になった周期の足の鉛直速度（直前の
    // 周期との差分）と、その後 50 ms の最大鉛直力。計画上の着地速度は 0
    // （遊脚の山は sin² で終端速度 0）なので、ここが大きければ「計画より早く
    // 地面に当たっている」= 自重の沈みや目標の遅れ。足音の当たり。
    let mut td_vz_sum = [0.0f64; 4];
    let mut td_vz_max = [0.0f64; 4];
    let mut td_n = [0usize; 4];
    let mut td_fmax_sum = [0.0f64; 4];
    let mut td_fmax_cur = [0.0f64; 4];
    let mut td_window = [0usize; 4];
    let mut prev_contact = [false; 4];
    // **トルクからの接地推定の答え合わせ**（`gait.contact_from_torque`）。
    // MuJoCo の接地（力 5 N で切った真偽値）との一致率と、真の垂直力に対する
    // 推定の誤差（RMS）。
    let mut est_contact_n = 0usize;
    let mut est_contact_agree = [0usize; 4];
    // 推定が接地と言ったが浮いていた（遊脚の慣性力を接地と誤る）/ 逆。
    let mut est_false_contact = [0usize; 4];
    let mut est_missed_contact = [0usize; 4];
    let mut est_fz_sq_err = [0.0f64; 4];
    let mut est_fz_n = [0usize; 4];
    let mut ground_contacts: std::collections::BTreeMap<String, usize> = Default::default();
    let start = plant.base_position().unwrap_or([0.0; 3]);
    let start_yaw = obs.imu.map(|m| m.rpy_rad[2]).unwrap_or(0.0);

    println!(
        "MuJoCo で歩容 {} / v=({vx:+.3}, {vy:+.3}, {wz:+.3}) / {:.0} Hz / {seconds:.1} s",
        gait.label(),
        cfg.control.rate_hz
    );
    // **操縦しているときは指令も出す。** 台本なら固定なので出さない。
    let show_pilot = !scripted;
    println!(
        "t[s]   状態         胴体 z[m]  roll   pitch  yaw    接地{}",
        if show_pilot { "  操縦" } else { "" }
    );

    // `--secs 0` で操縦者が止めるまで（Ctrl-C）。
    let steps = if seconds <= 0.0 && interactive {
        usize::MAX
    } else {
        (seconds / dt).ceil() as usize
    };
    let mut min_z = f64::INFINITY;
    let mut script_velocity = Velocity::ZERO;
    let mut publisher = crate::runner::open_viz(&viz_cfg)?;
    let period = Duration::from_secs_f64(dt);
    let mut next = Instant::now();
    let mut fell = None;

    for i in 0..steps {
        let t = i as f64 * dt;
        // **操縦者の終了要求。** キーボードは端末を raw モードにするので
        // Ctrl-C が SIGINT にならない。ここを見ないと止められない。
        if pilot.quit_requested() {
            println!("\n操縦者が終了を要求しました（{t:.1} s）");
            break;
        }
        // 台本のときだけ、立ち上がってから速度を入れる。プロポのときは
        // 操縦者が入れるので触らない。
        if scripted && controller.state() == State::Active {
            let since = *active_since.get_or_insert(t);
            let vx_now = vx_script
                .iter()
                .filter(|(at, _)| *at <= t - since)
                .last()
                .map(|(_, v)| *v)
                .unwrap_or(vx);
            script_velocity = Velocity {
                vx_m_s: vx_now,
                vy_m_s: vy,
                wz_rad_s: wz,
            };
        }
        let mut cmd = pilot.poll(obs.time);
        if scripted {
            cmd.velocity = script_velocity;
            if controller.state() == State::Active {
                let since = *active_since.get_or_insert(t);
                let elapsed = t - since;
                cmd.height_offset_m = height_script
                    .iter()
                    .filter(|(at, _)| *at <= elapsed)
                    .last()
                    .map(|(_, off)| *off)
                    .unwrap_or(height_offset);
                cmd.wbc = wbc_script
                    .iter()
                    .filter(|(at, _)| *at <= elapsed)
                    .last()
                    .map(|(_, req)| *req);
                cmd.knee_pattern = knee_script
                    .iter()
                    .filter(|(at, _)| *at <= elapsed)
                    .last()
                    .map(|(_, req)| *req);
            }
        }
        // 操縦（キー）か台本からの WBC の切り替え要求。台本が `cmd.wbc` を
        // 書いた**後**で見る。
        if let Some(w) = wbc.as_mut() {
            w.apply_request(cmd.wbc, &plant.capabilities().modes);
        }
        let measured = jointvec_from(&obs);
        let attitude = obs.imu.map(|m| m.rpy_rad).unwrap_or([0.0; 3]);
        let measured_qd = crate::estimator::velocities_from(&obs);
        // 関節トルクからの各足の鉛直力。接地推定（`contact_from_torque`）と、立って
        // 止まっているときの**重心の実測**に使う。
        let fz = estimator.foot_forces_from_torque(
            &measured,
            &measured_qd,
            &crate::estimator::torques_from(&obs),
            attitude,
            dt,
        );
        if controller.state() == State::FlippingKnees {
            flip_ticks += 1;
            flip_tilt_max[0] = flip_tilt_max[0].max(attitude[0].abs());
            flip_tilt_max[1] = flip_tilt_max[1].max(attitude[1].abs());
        }
        controller.observe_foot_forces(fz);
        if controller.is_standing_still() {
            let feet = controller.robot().feet_from_posture(&measured);
            if let Some((com_xy, fz_each)) = crate::estimator::com_from_foot_forces(&feet, &fz) {
                let model = controller.robot().body_inertia_at(&measured).com_body;
                let d = com_xy - nalgebra::Vector2::new(model.x, model.y);
                let dtl = dt;
                standing_off = Some(match standing_off {
                    Some((v, t)) => (v + (dtl / (dtl + 1.0)) * (d - v), t + dtl),
                    None => (d, dtl),
                });
                controller.observe_standing_com_offset(standing_off.filter(|(_, t)| *t >= 1.0).map(|(v, _)| v));
                if let Some(line) = com_report.push(
                    com_xy,
                    fz_each,
                    nalgebra::Vector2::new(model.x, model.y),
                    cfg.gait.com_offset_body_m,
                    weight_n,
                    dt,
                    5.0,
                ) {
                    log::info!("{line}");
                }
            }
        } else {
            com_report.reset();
            // 動き出したら測り直し（反転中はいま持っている値をそのまま使う）。
            if controller.state() != State::FlippingKnees {
                standing_off = None;
                controller.observe_standing_com_offset(None);
            }
        }
        if cfg.gait.contact_from_torque {
            let flags = estimator.contacts_from_forces(&fz, cfg.wbc.contact_force_threshold_n);
            if controller.state() == State::Active {
                est_contact_n += 1;
                let truth = plant.foot_forces();
                if let Some(leg) = std::env::var("MISA_CONTACT_TRACE").ok().and_then(|v| v.parse::<usize>().ok()) {
                    eprintln!("[contact] leg{leg} truth_fz={:+.2} truth_contact={:?} est_flag={:?} t={t:.3}",
                        truth.map(|f| f[leg]).unwrap_or(f64::NAN), obs.contacts.get(leg).copied().flatten(), flags[leg]);
                }
                for i in 0..4 {
                    let truth_flag = obs.contacts.get(i).copied().flatten();
                    match (flags[i], truth_flag) {
                        (Some(a), Some(b)) if a == b => est_contact_agree[i] += 1,
                        (Some(true), Some(false)) => est_false_contact[i] += 1,
                        (Some(false), Some(true)) => est_missed_contact[i] += 1,
                        _ => {}
                    }
                    if let (Some(f), Some(t)) = (fz[i], truth.map(|t| t[i])) {
                        est_fz_sq_err[i] += (f - t) * (f - t);
                        est_fz_n[i] += 1;
                    }
                }
            }
            // 上書き。推定できなかった足は Plant の値のまま。
            for i in 0..4 {
                if let (Some(c), Some(slot)) = (flags[i], obs.contacts.get_mut(i)) {
                    *slot = Some(c);
                }
            }
        }
        let mut out = controller.tick(&cmd, &measured, attitude, dt);
        // **目標角の変化率**（安全ゲートの前）。歩容が飛んだかはここにしか出ない。
        if let (Some(prev), true) = (prev_targets, dt > 1e-9) {
            for leg in 0..4 {
                for k in 0..3 {
                    let r = ((out.targets.legs[leg][k] - prev.legs[leg][k]) / dt).abs();
                    let i = leg * 3 + k;
                    if r > tgt_rate_max[i] {
                        tgt_rate_max[i] = r;
                        tgt_rate_at[i] = t;
                    }
                }
            }
        }
        prev_targets = Some(out.targets);
        if cfg.wbc.use_measured_contact {
            out.stance = crate::estimator::stance_with_measured_contact(out.stance, &obs);
        }
        let gyro = obs.imu.map(|m| m.gyro_rad_s).unwrap_or([0.0; 3]);
        // 膝の反転中も推定器は走らせたまま（2 脚支持の釣り合いがジャイロの一次遅れを
        // 見る。毎周期 reset するとフィルタが効かず、生の角速度の 1 周期ごとの
        // 揺れ ±7 mrad/s が速度項で ±4 mm の指令になり、立脚が 100 Hz で震えた）。
        if !matches!(controller.state(), State::Active | State::FlippingKnees) {
            estimator.reset();
        }
        let body = estimator.estimate(
            &measured,
            &measured_qd,
            &out.targets,
            attitude,
            gyro,
            obs.imu.map(|m| m.accel_m_s2),
            if cfg.gait.estimator_use_measured_contact {
                crate::estimator::stance_for_estimator(out.stance, &obs)
            } else {
                out.stance
            },
            dt,
        );
        // **シムは真値を持っている。** 位置保持の基準に入れる（実機では
        // モーションキャプチャ等がここに入る。無ければ脚オドメトリ）。
        // `--odom-only` は渡さない（実機と同じく、位置は脚オドメトリの積算だけ）。
        if let (Some(p), false) = (plant.base_position(), odom_only) {
            controller.observe_world_position([p[0], p[1]]);
        }
        controller.observe_body(&body);

        // 外乱を入れる。**押している最中と、その後 3 秒の最大を見る。**
        if let Some((at, dur, f)) = push {
            if !pushed && t >= at {
                pushed = true;
                plant.push(&root_link, f, dur);
                push_origin = plant.base_position();
                println!(
                    "  t={t:.2} s  外力 ({:.0}, {:.0}, {:.0}) N を {dur:.2} s",
                    f[0], f[1], f[2]
                );
            }
            if pushed && t < at + dur + 3.0 {
                let rpy = obs.imu.map(|m| m.rpy_rad).unwrap_or([0.0; 3]);
                push_roll_max = push_roll_max.max(rpy[0].abs());
                push_pitch_max = push_pitch_max.max(rpy[1].abs());
                // 鉛直からの傾き（roll と pitch の合成）。
                let tilt = (rpy[0].cos() * rpy[1].cos()).clamp(-1.0, 1.0).acos();
                for (k, after) in [1.0f64, 3.0].into_iter().enumerate() {
                    if push_tilt_at[k].is_none() && t >= at + dur + after {
                        push_tilt_at[k] = Some(tilt);
                    }
                }
                if let (Some(p), Some(o)) = (plant.base_position(), push_origin) {
                    // 押した向きへどれだけ流されたか（指令ぶんは引かない）。
                    let d = ((p[0] - o[0]).powi(2) + (p[1] - o[1]).powi(2)).sqrt();
                    push_dev_max = push_dev_max.max(d);
                }
            }
        }

        crate::dump::check_limits(&limits, &layout, &out.targets, t, &mut violations);

        if out.state == State::Active {
            if let Some(v) = body.velocity_world {
                est_dist_world[0] += v.x * dt;
                est_dist_world[1] += v.y * dt;
            }
            if let Some(p) = plant.base_position() {
                if active_start.is_none() {
                    active_start = Some(p);
                }
                // 調査用: 推定器の速度・高さと真値を並べる（MISA_EST_TRACE=<n>）。
                if est_every.is_some_and(|e| i % e == 0) {
                    let vt = [(p[0] - active_end[0]) / dt, (p[1] - active_end[1]) / dt];
                    let ve = body.velocity_world.unwrap_or_default();
                    // 関節速度の検算: Plant が報告する q̇ と、q の差分。
                    let fd = (measured.legs[0][1] - q_prev_fl_thigh) / dt;
                    eprintln!(
                        "[est] t={t:.3} st={}{}{}{} v_true=({:+.3},{:+.3}) v_est=({:+.3},{:+.3}) h_true={:.3} h_est={:.3} qd_FLthigh={:+.3} dq/dt={:+.3}",
                        out.stance[0] as u8, out.stance[1] as u8, out.stance[2] as u8, out.stance[3] as u8,
                        vt[0], vt[1], ve.x, ve.y, p[2], body.height_m.unwrap_or(f64::NAN),
                        measured_qd.legs[0][1], fd
                    );
                }
                // **目標と実速度を並べて書き出す**（`--csv PATH`）。実速度は
                // MuJoCo の真値の差分を機体座標へ回したもので、推定器を通して
                // いない。目標は歩容へ入った後のランプ済みの値。
                // **最初の 1 周期は書かない。** `active_end` がまだ原点なので
                // 差分が機体の絶対位置になってしまう。
                if let (Some(w), true) = (csv.as_mut(), active_ticks > 0) {
                    let vw = [(p[0] - active_end[0]) / dt, (p[1] - active_end[1]) / dt];
                    let yaw = out.planned_yaw_rad;
                    let (c, sn) = (yaw.cos(), yaw.sin());
                    let ve = body.velocity_world.unwrap_or_default();
                    let hold = controller.hold_target().unwrap_or([
                        p[0],
                        p[1],
                        obs.imu.map(|i| i.rpy_rad[2]).unwrap_or(0.0),
                    ]);
                    let _ = writeln!(
                        w,
                        "{t:.4},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},\
                         {:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5}",
                        cmd.velocity.vx_m_s,
                        cmd.velocity.vy_m_s,
                        cmd.velocity.wz_rad_s,
                        out.body_velocity[0],
                        out.body_velocity[1],
                        out.body_velocity[2],
                        vw[0] * c + vw[1] * sn,
                        -vw[0] * sn + vw[1] * c,
                        obs.imu.map(|i| i.gyro_rad_s[2]).unwrap_or(0.0),
                        ve.x * c + ve.y * sn,
                        -ve.x * sn + ve.y * c,
                        p[2],
                        obs.imu.map(|i| i.rpy_rad[0]).unwrap_or(0.0),
                        obs.imu.map(|i| i.rpy_rad[1]).unwrap_or(0.0),
                        obs.imu.map(|i| i.rpy_rad[2]).unwrap_or(0.0),
                        p[0],
                        p[1],
                        controller.stance_widen_now(),
                        // 保持していないときは「いまの位置と向き」を書く。描く
                        // 側で空欄を扱わずに済み、点は機体に重なって見えなくなる。
                        hold[0],
                        hold[1],
                        hold[2],
                    );
                }
                active_end = p;
            }
            active_ticks += 1;
            q_prev_fl_thigh = measured.legs[0][1];
            for i in 0..4 {
                match (out.stance[i], obs.contacts.get(i).copied().flatten()) {
                    (true, Some(false)) => plan_stance_no_contact[i] += 1,
                    (false, Some(true)) => contact_in_swing[i] += 1,
                    _ => {}
                }
            }
        }

        let plan = wbc
            .as_mut()
            .and_then(|w| w.tick(&out, &obs, &measured, &measured_qd, &body, dt));
        // **解が続けて使えなければ歩くのをやめる**（`wbc.reject_stop_s`。次の周期の速度指令から効く）。
        controller.wbc_stop_request(plan.as_ref().is_some_and(|p| p.status.stop_requested));
        // **目標の関節速度**（1 周期差分 × `[hardware] mit_velocity_feedforward`）。
        // MIT の q̇_d に載せて追従の遅れを消す。最初の周期は 0。
        let target_qd = {
            let k = cfg.hardware.mit_velocity_feedforward();
            let qd = match (k > 0.0, prev_targets, dt > 1e-6) {
                (true, Some(prev), true) => {
                    let mut v = crate::jointvec::JointVec::zeros();
                    for leg in 0..4 {
                        for j in 0..3 {
                            v.legs[leg][j] = k * (out.targets.legs[leg][j] - prev.legs[leg][j]) / dt;
                        }
                    }
                    Some(v)
                }
                (true, _, _) => Some(crate::jointvec::JointVec::zeros()),
                _ => None,
            };
            prev_targets = Some(out.targets);
            qd
        };
        // WBC が解いていない周期だけ、開ループの重力補償を τ_ff に載せる。
        // 歩容中と膝の反転中だけ（反転中は浮かせている脚が立脚フラグから
        // 外れているので、残りの脚に体重が配られる）。
        // **接地の重みは鈍らせる。** 0/1 で切り替えると τ_ff が階段状に入り、
        // 歩容の出入りと踏み替えのたびに機体が跳ねる（`gravity_feedforward_blend_s`）。
        // 歩容が回っていない相（起立・姿勢の遷移）は全脚接地として配る。
        {
            let want: [f64; 4] = match out.state {
                State::Relaxed => [0.0; 4],
                // 膝の反転中は**計画の足の高さから作った連続の重み**
                // （`ControlOutput::contact_weight`）。足がまだ床にいるうちに
                // 配り替えると機体が突き上げられる。
                State::FlippingKnees => out.contact_weight,
                State::Active => std::array::from_fn(|i| out.stance[i] as u8 as f64),
                _ => [1.0; 4],
            };
            let blend = cfg.control.gravity_feedforward_blend_s;
            let step = if blend > 1e-6 { dt / blend } else { 1.0 };
            for i in 0..4 {
                let d = (want[i] - contact_share[i]).clamp(-step, step);
                contact_share[i] += d;
            }
            // 脱力から通電したときに**脚自身の重力ぶん**が階段状に入るのも
            // 同じ時定数で鈍らせる（接地の配分とは別。遊脚にも要る項なので
            // 脚ごとの重みでは割れない）。
            let want_engage = if out.state == State::Relaxed { 0.0 } else { 1.0 };
            ff_engage += (want_engage - ff_engage).clamp(-step, step);
        }
        let gravity_ff = (plan.is_none()
            && ff_engage > 0.0
            && cfg.control.gravity_feedforward.is_on())
        .then(|| {
            estimator
                .gravity_feedforward(
                    &out.targets,
                    contact_share,
                    weight_n,
                    cfg.control.gravity_feedforward.with_weight(),
                )
                .scaled(cfg.control.gravity_feedforward_scale * ff_engage)
        });
        // 調査用: WBC の τ と Plant が実際に掛けたトルクを脚ごとに並べる
        // （README「調べ方」）。位置出力で立ち止まらせれば Plant 側は重力補償
        // そのものなので、モデルの検算になる。
        let tau_every = std::env::var("MISA_WBC_TAU")
            .ok()
            .and_then(|v| v.parse::<usize>().ok())
            .filter(|e| *e > 0);
        if tau_every.is_some_and(|e| i % e == 0) {
            if let Some(p) = plan.as_ref() {
                let mut line = format!("[tau] t={t:.3} h={:.3}", body.height_m.unwrap_or(f64::NAN));
                for leg in 0..2 {
                    line += &format!(" q{leg}[{:+.2},{:+.2},{:+.2}]", measured.legs[leg][0], measured.legs[leg][1], measured.legs[leg][2]);
                }
                for leg in 0..4 {
                    let mut w = Vec::new();
                    let mut m = Vec::new();
                    for k in 0..3 {
                        w.push(format!("{:+.2}", p.legs[leg][k].torque_nm));
                        let tm = obs
                            .get(misa_core::AxisId::new((leg * 3 + k) as u16))
                            .and_then(|a| a.torque_nm)
                            .unwrap_or(f64::NAN);
                        m.push(format!("{tm:+.2}"));
                    }
                    line += &format!(" L{leg} wbc[{}] meas[{}]", w.join(","), m.join(","));
                }
                eprintln!("{line}");
            }
        }
        let mut outgoing = crate::snapshot::command(
            &layout,
            &out.targets,
            cfg.hardware.default_max_speed_rad_s(),
            out.leg_mode == misa_hal::joint::JointMode::Idle,
            {
                // 膝の反転中はゲインを寄せる（無ければそのまま）。浮かせている脚には
                // `mit_gains_knee_flip_swing` があればそれ。
                // **方式で止めない。** 一度「脚が浮かない方式では使わない」に
                // したが、実機で効いたのは**止めること**ではなく**通常より
                // 柔らかくすること**だった（keel で kp 2000 → 100、基準の
                // 500 より下。2026-10-01）。表そのものを使わせないと、その
                // 調整ができなくなる。値はプロファイルで決める。
                let flipping = controller.state() == State::FlippingKnees;
                let ramp = cfg.hardware.mit_gains_ramp_s();
                let step = if ramp > 0.0 { dt / ramp } else { 1.0 };
                gain_blend = (gain_blend + if flipping { step } else { -step }).clamp(0.0, 1.0);
                cfg.hardware.mit_gains().map(|base| {
                    // **着いたままの方式は別の表。** 向きが逆なので 1 つにできない
                // （[`Controller::knee_flip_keeps_feet_down`]）。
                let flip = if controller.knee_flip_keeps_feet_down() {
                    cfg.hardware
                        .mit_gains_knee_flip_planted()
                        .or_else(|| cfg.hardware.mit_gains_knee_flip())
                } else {
                    cfg.hardware.mit_gains_knee_flip()
                };
                    let swing = cfg.hardware.mit_gains_knee_flip_swing().or(flip);
                    std::array::from_fn(|leg| {
                        let target = if flipping && !out.stance[leg] { swing } else { flip };
                        match target {
                            Some(t) => misa_hal::config::MitGains::lerp(base, t, gain_blend),
                            None => base,
                        }
                    })
                })
            },
            plan.as_ref(),
            gravity_ff.as_ref(),
            target_qd.as_ref(),
        );
        if let Some(p) = plan.as_ref() {
            wbc_ticks += 1;
            if p.status.rejected {
                wbc_rejected += 1;
            }
        }
        // **実機と同じゲートを通す**（`--safety-gate`）。既定は影のまま。
        //
        // 影で回すと記録には残るが指令は変わらないので、**ゲートが歩容に
        // 何をするかがシムでは見えない**。トルクのレート制限のように
        // 「実機でだけ効く」ものを実機の前に確かめるための口。
        // **外乱から立ち直る窓を開ける。** 引き金は捕捉点パルスと同じ
        // 「速度誤差が不感帯を超えた」。踏み出しの目標は正当に速いので、
        // ここで言っておかないとゲートが異常と見なして削る。
        if cfg.gait.recovery_target_rate_rad_s > 0.0 || cfg.gait.recovery_torque_scale > 0.0 {
            let db = cfg.gait.mpc_capture_point_deadband_m_s;
            if db > 0.0 {
                if let Some(v) = body.velocity_world {
                    let yaw = out.planned_yaw_rad;
                    let (c, sn) = (yaw.cos(), yaw.sin());
                    let vx_b = v.x * c + v.y * sn;
                    let vy_b = -v.x * sn + v.y * c;
                    let err = ((vx_b - out.body_velocity[0]).powi(2)
                        + (vy_b - out.body_velocity[1]).powi(2))
                    .sqrt();
                    if err > db {
                        gate.begin_recovery(std::time::Duration::from_millis(200));
                    }
                }
            }
        }
        if use_gate {
            let verdict = gate.apply(&mut outgoing, &obs, Duration::from_secs_f64(dt));
            gate_torque_rate += verdict.torque_rate_limited.len();
            gate_torque += verdict.torque_limited.len();
            if verdict.recovery_active {
                gate_recovery += 1;
            }
        }
        // 実トルクと実速度から電流と機械出力を積む。**歩容中だけ。**
        if out.state == crate::controller::State::Active {
            let kt = cfg.wbc.torque_constant_nm_per_a;
            cur_n += 1;
            let mut amps = 0.0;
            let mut mech = 0.0;
            for leg in 0..4 {
                for k in 0..3 {
                    let id = misa_core::AxisId::new((leg * 3 + k) as u16);
                    let tau = obs.get(id).and_then(|a| a.torque_nm).unwrap_or(0.0);
                    let w = measured_qd.legs[leg][k];
                    mech += (tau * w).abs();
                    if let Some(kt) = kt {
                        let a = (tau / kt[k]).abs();
                        amps += a;
                        cur_sum_sq[k] += a * a;
                        if a > cur_max[k] {
                            cur_max[k] = a;
                        }
                    }
                }
            }
            bus_mech_sum += mech;
            bus_mech_max = bus_mech_max.max(mech);
            amp_sum_max = amp_sum_max.max(amps);
        }
        for i in 0..12 {
            let tau = outgoing
                .get(misa_core::AxisId::new(i as u16))
                .map(|a| a.torque_ff_nm)
                .unwrap_or(0.0);
            let d = (tau - prev_tau[i]).abs();
            if d > tau_step_max[i] {
                tau_step_max[i] = d;
                tau_step_at[i] = t;
            }
            prev_tau[i] = tau;
        }
        if let Some(rec) = recorder.as_ref() {
            let mut shadow = outgoing.clone();
            let verdict =
                shadow_gate.apply(&mut shadow, &obs, Duration::from_secs_f64(dt));
            rec.push(misa_core::record::Frame {
                seq: i as u64,
                time: obs.time,
                intent: cmd.clone(),
                observation: obs.clone(),
                command: outgoing.clone(),
                verdict,
            });
        }
        plant.exchange(&outgoing, &mut obs)?;

        // **追従誤差は歩幅と比べて意味を持つ。** 誤差が歩幅を超えていれば、
        // 歩容をどう振っても結果は動力学の都合で決まる。立ち上がりは
        // 大きく外れて当たり前なので、歩容に入ってからだけ数える。
        if out.state == State::Active {
            for (i, e) in track_sum.iter_mut().enumerate() {
                let id = misa_core::AxisId::new(i as u16);
                let (Some(c), Some(o)) = (outgoing.get(id), obs.get(id)) else {
                    continue;
                };
                let d = (c.position_rad - o.position_rad).abs();
                *e += d;
                if d > track_max[i] {
                    track_max[i] = d;
                }
            }
            track_n += 1;
        }

        // **遊脚が地面から離れているか。**
        //
        // 指令の `swing_height_m` だけ上がっていなければ、足は遊脚のあいだ
        // 地面を前へ引きずり、胴体を後ろへ押す。**接地率だけ見ていても
        // 「浮いていない」とは分かるが、どれだけ足りないかは分からない。**
        if out.state == State::Active {
            for (i, p) in plant.foot_positions().iter().enumerate() {
                let Some(p) = p else { continue };
                if obs.contacts.get(i).copied().flatten() == Some(false) && p[2] > clear_max[i] {
                    clear_max[i] = p[2];
                }
                if p[2] < clear_min[i] {
                    clear_min[i] = p[2];
                }
            }
        }

        // **接地している足が地面の上を滑っていないか。**
        //
        // 歩容は「接地中の足を胴体に対して -v で引く」ことで前へ進む。足が
        // 地面に対して静止していれば胴体はぴったり v で進む。**滑っていれば、
        // 指令より速くも遅くもなる**ので、進んだ距離が指令と合わないときに
        // 追従誤差と並べて見る値。
        {
            let fp = plant.foot_positions();
            let truth_f = plant.foot_forces();
            for (i, p) in fp.iter().enumerate() {
                let (Some(p), Some(prev)) = (p, foot_prev[i]) else {
                    foot_prev[i] = *p;
                    continue;
                };
                // 着地の瞬間と、その後 50 ms の最大鉛直力。
                let now_contact = obs.contacts.get(i).copied().flatten() == Some(true);
                if out.state == State::Active && now_contact && !prev_contact[i] && dt > 0.0 {
                    let vz = (p[2] - prev[2]) / dt;
                    td_vz_sum[i] += vz.abs();
                    td_vz_max[i] = td_vz_max[i].max(vz.abs());
                    td_n[i] += 1;
                    if td_window[i] > 0 {
                        td_fmax_sum[i] += td_fmax_cur[i];
                    }
                    td_fmax_cur[i] = 0.0;
                    td_window[i] = (0.05 / dt).round().max(1.0) as usize;
                }
                if td_window[i] > 0 {
                    if let Some(f) = truth_f.map(|f| f[i]) {
                        td_fmax_cur[i] = td_fmax_cur[i].max(f);
                    }
                    td_window[i] -= 1;
                    if td_window[i] == 0 {
                        td_fmax_sum[i] += td_fmax_cur[i];
                        td_fmax_cur[i] = 0.0;
                    }
                }
                prev_contact[i] = now_contact;
                if out.state == State::Active && obs.contacts.get(i).copied().flatten() == Some(true)
                {
                    let d = ((p[0] - prev[0]).powi(2) + (p[1] - prev[1]).powi(2)).sqrt();
                    slip_sum[i] += d;
                    slip_fwd_sum[i] += (p[0] - prev[0]) * start_yaw.cos() + (p[1] - prev[1]) * start_yaw.sin();
                    slip_n[i] += 1;
                }
                foot_prev[i] = Some(*p);
            }
        }

        // **ヨーは ±π で折り返す。** そのままだと旋回の総量も向きも読めない
        // （+0.5 rad/s を 14 秒で +7 rad 回るのに、表示は -171° になる）。
        // 差分を畳んで足し込む。
        {
            let y = obs.imu.map(|m| m.rpy_rad[2]).unwrap_or(0.0);
            let mut d = y - yaw_prev;
            while d > std::f64::consts::PI {
                d -= std::f64::consts::TAU;
            }
            while d < -std::f64::consts::PI {
                d += std::f64::consts::TAU;
            }
            yaw_total += d;
            yaw_prev = y;
        }

        let z = plant.base_position().map(|p| p[2]).unwrap_or(f64::NAN);
        min_z = min_z.min(z);
        // **足以外が地面に触れていたら、それは歩行ではない。** 数えておいて
        // 最後に出す。毎周期出すと流れてしまう。
        for body in plant.non_foot_ground_contacts() {
            *ground_contacts.entry(body).or_insert(0usize) += 1;
        }
        let att = obs.imu.map(|m| m.rpy_rad).unwrap_or([0.0; 3]);
        // **転倒は姿勢で見る。** 高さだけだとしゃがんだ姿勢と区別が付かない。
        if fell.is_none() && (att[0].abs() > 1.0 || att[1].abs() > 1.0) {
            fell = Some(t);
        }
        // **planned（指令）と measured（MuJoCo の実測）を両方流す。**
        // 受け側はゴーストで重ねて描くので、追従できていない軸が目で分かる。
        if let Some(p) = publisher.as_mut() {
            let view = controller.body_view();
            // 実測側の高さは脚オドメトリ（接地足が無い周期は計画のまま）。
            let measured_body = viz::BodyView {
                rp: [att[0], att[1]],
                z: body.height_m.unwrap_or(view.z),
                ..view
            };
            let planned = out.targets;
            p.maybe_publish(|seq| {
                viz::Frames::both(
                    viz::frame(seq, t, &planned, &view),
                    viz::frame(seq, t, &measured, &measured_body),
                )
            });
        }

        if realtime {
            next += period;
            let now = Instant::now();
            if next > now {
                std::thread::sleep(next - now);
            } else {
                next = now;
            }
        }

        // フレームは時刻で刻む。制御周期と動画のフレームレートは別物。
        if let Some(fps) = video {
            if t >= next_frame_at {
                #[cfg(feature = "render")]
                plant.capture()?;
                next_frame_at += 1.0 / fps.max(1.0);
            }
        }

        if i % every == 0 {
            let feet: String = obs
                .contacts
                .iter()
                .map(|c| match c {
                    Some(true) => '■',
                    Some(false) => '□',
                    None => '?',
                })
                .collect();
            println!(
                "{t:5.2}  {:<12} {z:8.3}  {:+.3} {:+.3} {:+.3}  {feet}{}",
                out.state.label(),
                att[0],
                att[1],
                att[2],
                if show_pilot {
                    format!(
                        "  {}  [{} / WBC {}]",
                        pilot.status_line(),
                        controller.controller_kind().label(),
                        match wbc.as_ref() {
                            Some(w) if w.is_active() => w.output().label(),
                            _ => "OFF",
                        }
                    )
                } else {
                    String::new()
                }
            );
        }
    }

    if let Some(rec) = recorder {
        let dropped = rec.dropped();
        match rec.finish() {
            Ok(n) if dropped == 0 => println!("{n} 周期を記録しました"),
            Ok(n) => println!("{n} 周期を記録しました（{dropped} 周期は取りこぼし）"),
            Err(e) => return Err(e),
        }
    }

    #[cfg(feature = "render")]
    if video.is_some() {
        println!("{} フレーム書きました", plant.frames());
    }
    // **`render` 無しでは `video` は None のまま使われない。** 未使用の
    // 警告だけを消す（`&mut` を取ると、あちらでは `mut` が付いていないので
    // ビルドが落ちる。実際 `--features sim` 単体が通らなくなっていた）。
    let _ = &video;

    let end = plant.base_position().unwrap_or([f64::NAN; 3]);
    // **世界座標の移動量だけでは「前へ歩いたか」は分からない。** 機体が
    // ヨーしていれば前進が世界の −x に出る。歩容の指令は機体座標なので、
    // 出発時の向きへ射影した前後・左右も添える。
    let (dx, dy) = (end[0] - start[0], end[1] - start[1]);
    let (s0, c0) = start_yaw.sin_cos();
    let (fwd, lat) = (dx * c0 + dy * s0, -dx * s0 + dy * c0);
    let yaw_end = obs.imu.map(|m| m.rpy_rad[2]).unwrap_or(f64::NAN);
    println!(
        "\n終端 胴体位置 ({:+.3}, {:+.3}, {:+.3})  最低高さ {min_z:.3} m",
        end[0], end[1], end[2]
    );
    println!(
        "機体座標の移動 前後 {fwd:+.3} m / 左右 {lat:+.3} m  回った量 {:+.1}°（いまの向き {:+.1}°）",
        yaw_total.to_degrees(),
        yaw_end.to_degrees()
    );
    if let Some(p0) = active_start {
        let (edx, edy) = (est_dist_world[0], est_dist_world[1]);
        let est_fwd = edx * c0 + edy * s0;
        let (tdx, tdy) = (active_end[0] - p0[0], active_end[1] - p0[1]);
        let true_fwd = tdx * c0 + tdy * s0;
        let secs = active_ticks as f64 * dt;
        println!(
            "歩容中 {secs:.1} s の前後距離  真値 {true_fwd:+.3} m（平均 {:+.3} m/s） / 推定器の積分 {est_fwd:+.3} m（{:+.3} m/s）",
            true_fwd / secs.max(1e-9),
            est_fwd / secs.max(1e-9)
        );
        if plan_stance_no_contact.iter().chain(contact_in_swing.iter()).any(|&n| n > 0) {
            let s: String = (0..4)
                .map(|i| {
                    format!(
                        "{} {:.0}%/{:.0}%  ",
                        ["FL", "FR", "RL", "RR"][i],
                        100.0 * plan_stance_no_contact[i] as f64 / active_ticks.max(1) as f64,
                        100.0 * contact_in_swing[i] as f64 / active_ticks.max(1) as f64
                    )
                })
                .collect();
            println!("計画と接地のずれ（立脚なのに浮いている % / 遊脚なのに乗っている %）  {s}");
        }
    }
    if est_contact_n > 0 {
        let s: String = (0..4)
            .map(|i| {
                format!(
                    "{} {:.0}%/{:.1}N  ",
                    ["FL", "FR", "RL", "RR"][i],
                    100.0 * est_contact_agree[i] as f64 / est_contact_n as f64,
                    (est_fz_sq_err[i] / est_fz_n[i].max(1) as f64).sqrt()
                )
            })
            .collect();
        println!("トルクからの接地推定（MuJoCo の接地との一致 % / 垂直力の誤差 RMS）  {s}");
        let s: String = (0..4)
            .map(|i| {
                format!(
                    "{} {:.0}%/{:.0}%  ",
                    ["FL", "FR", "RL", "RR"][i],
                    100.0 * est_false_contact[i] as f64 / est_contact_n as f64,
                    100.0 * est_missed_contact[i] as f64 / est_contact_n as f64
                )
            })
            .collect();
        println!("  うち 浮いているのに接地と言った % / 接地なのに浮いていると言った %  {s}");
    }
    if clear_max.iter().any(|v| v.is_finite()) {
        let s: String = (0..4)
            .map(|i| {
                format!(
                    "{} {:.3}  ",
                    ["FL", "FR", "RL", "RR"][i],
                    clear_max[i] - clear_min[i]
                )
            })
            .collect();
        println!("遊脚で上がった高さ [m]（gait.swing_height_m に届いているか）  {s}");
    }
    if tgt_rate_max.iter().any(|r| *r > 0.0) {
        let mut idx: Vec<usize> = (0..12).collect();
        idx.sort_by(|a, b| tgt_rate_max[*b].total_cmp(&tgt_rate_max[*a]));
        let s: String = idx
            .iter()
            .take(4)
            .map(|&i| {
                format!(
                    "{} {:.1} ({:.2} s)  ",
                    misa_hal::joint::joint_names()[i / 3][i % 3].trim_end_matches("_joint"),
                    tgt_rate_max[i],
                    tgt_rate_at[i]
                )
            })
            .collect();
        println!("目標角の最大変化率 [rad/s]（安全ゲートの前。上位 4 軸）  {s}");
    }
    if tau_step_max.iter().any(|r| *r > 1e-9) {
        let mut idx: Vec<usize> = (0..12).collect();
        idx.sort_by(|a, b| tau_step_max[*b].total_cmp(&tau_step_max[*a]));
        let s: String = idx
            .iter()
            .take(4)
            .map(|&i| {
                format!(
                    "{} {:.1} ({:.2} s)  ",
                    misa_hal::joint::joint_names()[i / 3][i % 3].trim_end_matches("_joint"),
                    tau_step_max[i],
                    tau_step_at[i]
                )
            })
            .collect();
        println!("前置トルクの最大段差 [N·m/周期]（歩容の出入りで階段状に入っていないか。上位 4 軸）  {s}");
    }
    if use_gate {
        println!(
            "安全ゲート（--safety-gate）が丸めた延べ軸数  トルク {gate_torque} / トルクの変化率 {gate_torque_rate} / 復帰の窓が開いた周期 {gate_recovery}"
        );
    }
    if pushed {
        let f = |v: Option<f64>| v.map(|x| x.to_degrees()).unwrap_or(f64::NAN);
        println!(
            "外乱の応答  傾き最大 roll {:.2}° / pitch {:.2}°  \
             戻り 1 s 後 {:.2}° / 3 s 後 {:.2}°  流された {:.3} m（**流されるのは可**）",
            push_roll_max.to_degrees(),
            push_pitch_max.to_degrees(),
            f(push_tilt_at[0]),
            f(push_tilt_at[1]),
            push_dev_max
        );
    }
    if cur_n > 0 {
        let n = cur_n as f64;
        println!(
            "機械出力 [W]（Σ|τ·ω|、歩容中）  平均 {:.1}  最大 {:.1}",
            bus_mech_sum / n,
            bus_mech_max
        );
        if let Some(kt) = cfg.wbc.torque_constant_nm_per_a {
            let names = ["hip", "thigh", "calf"];
            let s: String = (0..3)
                .map(|k| {
                    format!(
                        "{} {:.1}/{:.1}  ",
                        names[k],
                        (cur_sum_sq[k] / (4.0 * n)).sqrt(),
                        cur_max[k]
                    )
                })
                .collect();
            println!("相電流 [A]（実効/最大、1 軸あたり。Kt = {kt:?}）  {s}");
            println!(
                "12 軸の相電流の和の最大  {amp_sum_max:.1} A                   **これは電源電流ではない**（電源側は 機械出力/η + 銅損 を電圧で割る）"
            );
        }
    }
    if wbc_ticks > 0 {
        println!(
            "WBC の解を検算で捨てた周期  {wbc_rejected} / {wbc_ticks}（{:.1} %）",
            wbc_rejected as f64 / wbc_ticks as f64 * 100.0
        );
    }
    if td_n.iter().any(|&n| n > 0) {
        let s: String = (0..4)
            .map(|i| {
                let n = td_n[i].max(1) as f64;
                format!(
                    "{} {:.2}/{:.2} m/s {:.0} N  ",
                    ["FL", "FR", "RL", "RR"][i],
                    td_vz_sum[i] / n,
                    td_vz_max[i],
                    td_fmax_sum[i] / n
                )
            })
            .collect();
        println!("着地の衝撃（足の鉛直速度 平均/最大、着地後 50 ms の最大鉛直力の平均。計画は 0 m/s）  {s}");
    }
    if slip_n.iter().any(|&n| n > 0) {
        let s: String = (0..4)
            .map(|i| {
                format!(
                    "{} {:.3}  ",
                    ["FL", "FR", "RL", "RR"][i],
                    slip_sum[i] / (slip_n[i].max(1) as f64) / dt
                )
            })
            .collect();
        println!("\n接地中の足の滑り [m/s]（0 に近いほど良い）  {s}");
        let s: String = (0..4)
            .map(|i| {
                format!(
                    "{} {:+.3}  ",
                    ["FL", "FR", "RL", "RR"][i],
                    slip_fwd_sum[i] / (slip_n[i].max(1) as f64) / dt
                )
            })
            .collect();
        println!("  うち進行方向の成分（正 = 足が前へ流れる = 脚オドメトリが遅く読む）  {s}");
    }
    if track_n > 0 {
        println!("\n追従誤差（歩容中 {track_n} 周期の平均 / 最大） [rad]");
        for (leg, names) in misa_hal::joint::joint_names().iter().enumerate() {
            let mut line = String::new();
            for (k, jn) in names.iter().enumerate() {
                let i = leg * 3 + k;
                line.push_str(&format!(
                    "{:<6}{:.3}/{:.3}  ",
                    jn.get(3..jn.len() - 6).unwrap_or(jn),
                    track_sum[i] / track_n as f64,
                    track_max[i]
                ));
            }
            println!("  {}  {line}", ["FL", "FR", "RL", "RR"][leg]);
        }
    }
    if !ground_contacts.is_empty() {
        let total = steps.min(1 + (seconds / dt) as usize);
        println!("\n**足以外が接地しています**（歩行ではなく、これに乗っているかもしれません）:");
        let mut rows: Vec<_> = ground_contacts.iter().collect();
        rows.sort_by_key(|(_, n)| std::cmp::Reverse(**n));
        for (body, n) in rows.iter().take(8) {
            println!("  {body}  {:.0}% の周期", 100.0 * **n as f64 / total as f64);
        }
    }
    if !violations.is_empty() {
        println!("\n可動域を超えた指令が {} 件あります:", violations.len());
        for v in violations.iter().take(20) {
            println!("  {v}");
        }
    }
    match fell {
        Some(t) => Err(format!("**転倒しました**（t={t:.2} s で胴体が 1 rad 以上傾いた）")),
        None if !violations.is_empty() => Err(format!(
            "可動域を超える指令が {} 件出ています。この結果を歩容の良し悪しの\
             判断に使わないでください（脚が可動域に当たって長さが変わります）",
            violations.len()
        )),
        None => {
            println!("転倒なし");
            if flip_ticks > 0 {
                println!(
                    "膝の反転中の胴体の傾き 最大: roll {:.1}° / pitch {:.1}°（{:.1} s、MIT ゲイン {}）",
                    flip_tilt_max[0].to_degrees(),
                    flip_tilt_max[1].to_degrees(),
                    flip_ticks as f64 * dt,
                    // **基準より硬いか柔らかいかも言う。** 実機で効いたのは
                    // 柔らかくするほうだった（2026-10-01）。
                    {
                    let used = if controller.knee_flip_keeps_feet_down() {
                        cfg.hardware
                            .mit_gains_knee_flip_planted()
                            .or_else(|| cfg.hardware.mit_gains_knee_flip())
                    } else {
                        cfg.hardware.mit_gains_knee_flip()
                    };
                    match (used, cfg.hardware.mit_gains()) {
                        (Some(g), Some(b)) => format!(
                            "反転中 kp {:?} / kd {:?}（基準 kp {:?} より{}。{}）",
                            g.kp,
                            g.kd,
                            b.kp,
                            if g.kp[0] < b.kp[0] { "柔らかい" } else if g.kp[0] > b.kp[0] { "硬い" } else { "同じ" },
                            if controller.knee_flip_keeps_feet_down() { "着いたまま用" } else { "脚を浮かせる用" }
                        ),
                        (Some(g), None) => format!("反転中 kp {:?} / kd {:?}", g.kp, g.kd),
                        (None, _) => "切り替え無し".to_string(),
                    }
                    }
                );
            }
            Ok(())
        }
    }
}

fn jointvec_from(obs: &misa_core::Observation) -> crate::jointvec::JointVec {
    let mut q = crate::jointvec::JointVec::zeros();
    for leg in 0..4 {
        for k in 0..3 {
            if let Some(a) = obs.get(misa_core::AxisId::new((leg * 3 + k) as u16)) {
                q.legs[leg][k] = a.position_rad;
            }
        }
    }
    if let Some(a) = obs.get(misa_core::AxisId::new(12)) {
        q.arm = a.position_rad;
    }
    q
}

