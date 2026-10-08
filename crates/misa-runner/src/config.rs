//! アプリ設定（TOML）。実機設定 (`misa_hal::config`) と同じファイルに同居する。
//!
//! ファイル 1 枚に `[hardware]` と `[control] [gait] [teleop] [poses]` を並べる
//! 形にしてある。配線とチューニングを別ファイルに分けると、現場で片方だけ
//! 持ち出して食い違う。

use misa_hal::config::HardwareConfig;
use serde::{Deserialize, Serialize};

use crate::teleop::TeleopConfig;

/// 設定全体。
///
/// **`name` はファイルの先頭に置くこと。** TOML ではテーブル見出しより後ろに
/// 書いた素のキーは、そのテーブルの中身として読まれる。フィールド順が
/// そのまま `to_toml` の出力順になるので、ここの並びが仕様になる。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AppConfig {
    /// ロボット名。プロファイル 1 枚 = ロボット 1 台の識別子。
    ///
    /// ログの見出しに出るほか、**実行時の資源名に入る**（脚バスの flock、
    /// マルチターン原点の目印）。同一ホストで 2 台動かしたときに、
    /// 一方のロックがもう一方を弾かないようにするため。
    /// パスに入るので [`AppConfig::validate`] で文字種を縛っている。
    #[serde(default = "default_robot_name")]
    pub name: String,
    #[serde(default)]
    pub control: ControlConfig,
    #[serde(default)]
    pub gait: GaitTuning,
    #[serde(default)]
    pub teleop: TeleopConfig,
    #[serde(default)]
    pub poses: PoseConfig,
    #[serde(default)]
    pub hardware: HardwareConfig,
    /// 全身制御（WBC）。**既定は無効**で、書かなければ従来どおり歩容の
    /// IK 出力をそのまま位置制御で流す。
    #[serde(default)]
    pub wbc: WbcConfig,
    /// 脚以外の軸。**機体ごとに数も役割も違う。**
    ///
    /// namiashi は腕 1 軸、namiashi2 は車輪 4 軸。歩容は触らないので、ここに
    /// 書いてあるかどうかで軸表の長さと `Command` / `Observation` の長さが
    /// 決まる。書かなければ補助軸なしの機体になる。
    #[serde(default = "default_aux_axes")]
    pub aux: Vec<AuxAxis>,
}

/// 脚以外の軸 1 本。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AuxAxis {
    /// モデル（`.misa`）の関節名。軸表の照合キー。
    pub joint: String,
    #[serde(default)]
    pub role: AuxRole,
}

/// 補助軸の役割。**何に使う軸かは制御則の側の関心事**なので、
/// ここで名指しする（機体固有の名前は持ち込まない）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AuxRole {
    /// 胴体の傾きを打ち消す軸（チキンヘッド）。**1 台に 1 本まで。**
    Head,
    /// 車輪。歩容もチキンヘッドも触らない。
    Wheel,
    /// それ以外。観測だけする。
    #[default]
    Other,
}

/// namiashi の腕。プロファイルが `[[aux]]` を書かなかったときの既定。
fn default_aux_axes() -> Vec<AuxAxis> {
    vec![AuxAxis {
        joint: misa_hal::joint::ARM_JOINT_NAME.into(),
        role: AuxRole::Head,
    }]
}

impl Default for AppConfig {
    fn default() -> Self {
        Self {
            name: default_robot_name(),
            control: ControlConfig::default(),
            gait: GaitTuning::default(),
            teleop: TeleopConfig::default(),
            poses: PoseConfig::default(),
            hardware: HardwareConfig::default(),
            wbc: WbcConfig::default(),
            aux: default_aux_axes(),
        }
    }
}

/// プロファイルが名前を書いていないときの既定。
///
/// 実機を持つプロファイルは必ず自分の名前を書く前提だが、`--robot` を
/// 付けずに既定値で立ち上げる経路があるので、そこでも資源名が決まるように
/// しておく。
fn default_robot_name() -> String {
    "robot".into()
}

impl AppConfig {
    pub fn from_toml(text: &str) -> Result<Self, String> {
        // **`[hardware]` が無いファイルは設定として受け取らない。**
        //
        // 全フィールドに serde の既定値が入っているので、**TOML なら何でも
        // 「設定」として通ってしまう**。実際、モデルの `.misa` を
        // `--config` に渡すと「設定: OK」と出て、ゼロ点 0 / 符号 +1 の
        // **未校正の既定値**で実機を動かせてしまった。
        //
        // 既定値で走らせたい正規の入口は `--config` を**付けない**こと。
        // ファイルを指定した以上、その中身が設定であることを確かめる。
        let raw: toml::Value =
            toml::from_str(text).map_err(|e| format!("TOML の解析に失敗: {e}"))?;
        if raw.get("hardware").is_none() {
            let looks_like_model = raw.get("pose").is_some() || raw.get("joint").is_some();
            return Err(format!(
                "設定ファイルに [hardware] がありません{}。\
                 既定値で走らせたいなら --config を付けないでください",
                if looks_like_model {
                    "（`[[pose]]` があります — **モデルファイルを渡していませんか**）"
                } else {
                    ""
                }
            ));
        }
        let cfg: AppConfig = toml::from_str(text).map_err(|e| format!("TOML の解析に失敗: {e}"))?;
        cfg.validate()?;
        Ok(cfg)
    }

    pub fn load(path: impl AsRef<std::path::Path>) -> Result<Self, String> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path)
            .map_err(|e| format!("{} を読めません: {e}", path.display()))?;
        Self::from_toml(&text)
    }

    /// トルク指令の単位が実機と食い違っていれば、その理由を返す。
    ///
    /// **`torque_constant_nm_per_a` を書いていないシリアル構成では、
    /// `set_torque` に渡した数がそのまま電流 (A) として線に乗る**
    /// （`lkmotor_driver::MotorConfig::current_units` が `Kt = 1/減速比` を
    /// 選ぶため）。WBC が出すのは N·m なので、そのまま流すと 12 軸ぶんの
    /// N·m が A に読み替えられる。namiashi の定格 1.5 N·m なら 1 軸 1.5 A、
    /// 12 軸で 18 A — 電源の電流制限 5 A（`doc/motor_map.md`）を大きく超えて
    /// レールが崩壊する。**復帰できても、その瞬間に 12 軸が同時に脱力する。**
    ///
    /// **これは実機（シリアル）だけの話。** `sim` のトルクは MuJoCo へ行く
    /// ので単位は N·m のまま正しい。したがって設定の検証では落とさず、
    /// 実機の [`misa_core::PlantCaps`] から `Torque` を外す形で止める
    /// （[`crate::plant::SerialPlant`]）。ここはその理由を人に見せるため。
    pub fn torque_unit_mismatch(&self) -> Option<String> {
        let serial = self.hardware.serial().ok()?;
        if serial.legs.torque_constant_nm_per_a.is_some() {
            return None;
        }
        Some(
            "[hardware.legs] に torque_constant_nm_per_a がないので、\
             トルク指令は N·m ではなく電流 (A) として線に乗ります"
                .into(),
        )
    }

    pub fn to_toml(&self) -> Result<String, String> {
        toml::to_string_pretty(self).map_err(|e| format!("TOML の生成に失敗: {e}"))
    }

    /// 傾きを報告するしきい値 [rad]。`0` なら無効。
    ///
    /// 省略時は**意図して傾ける量 + 0.3 rad**（最低 0.5 rad = 29°）。
    /// `sim` が転倒と判定するのは 1 rad なので、その内側で先に声を上げる。
    pub fn max_tilt_rad(&self) -> f64 {
        match self.control.max_tilt_rad {
            Some(v) => v,
            None => (self.gait.body_attitude_max_rad + 0.3).max(0.5),
        }
    }

    pub fn validate(&self) -> Result<(), String> {
        // **名前はファイル名になる。** flock と目印のパスに入るので、
        // `/` や `..` が混ざると別のディレクトリを触りに行く。
        if self.name.is_empty() {
            return Err("name が空です。ロボット名を書いてください".into());
        }
        self.control.leg_joint_names.validate()?;
        for (name, hz) in [
            ("gait.imu_gyro_lpf_hz", self.gait.imu_gyro_lpf_hz),
            ("gait.estimator_velocity_lpf_hz", self.gait.estimator_velocity_lpf_hz),
        ] {
            if !(hz.is_finite() && hz >= 0.0) {
                return Err(format!("{name} = {hz} は 0 以上の Hz で書いてください（0 で無し）"));
            }
        }
        if !(self.gait.knee_flip_phase_s > 0.05 && self.gait.knee_flip_phase_s.is_finite()) {
            return Err(format!("gait.knee_flip_phase_s = {} は 0.05 s より長く", self.gait.knee_flip_phase_s));
        }
        if !self.gait.knee_flip_out_z_m.is_finite() {
            return Err(format!("gait.knee_flip_out_z_m = {} が数でない", self.gait.knee_flip_out_z_m));
        }
        if self.gait.knee_flip_style == KneeFlipStyle::Rest && self.gait.knee_flip_rest_height_m.is_none() {
            return Err(format!(
                "gait.knee_flip_style = {:?} には knee_flip_rest_height_m（車輪・腹に載ったときの胴体高さ）が要ります",
                self.gait.knee_flip_style
            ));
        }
        let bk = self.gait.knee_flip_balance_gains;
        let bmax = self.gait.knee_flip_balance_max_m;
        let brate = self.gait.knee_flip_balance_rate_m_s;
        let (blpf, bslpf) = (self.gait.knee_flip_balance_lpf_hz, self.gait.knee_flip_balance_sdot_lpf_hz);
        let (pl, ph, pr) = (self.gait.knee_flip_probe_lift_m, self.gait.knee_flip_probe_hold_s, self.gait.knee_flip_probe_rounds);
        let sp = self.gait.knee_flip_stand_phase_s;
        if !(0.2..3.0).contains(&sp) {
            return Err(format!("gait.knee_flip_stand_phase_s = {sp} は 0.2〜3 s で"));
        }
        if let Some(h) = self.gait.knee_flip_height_m {
            if !(0.1..0.6).contains(&h) {
                return Err(format!("gait.knee_flip_height_m = {h} は 0.1〜0.6 m で"));
            }
        }
        let (sh, so) = (self.gait.knee_flip_stand_height_m.unwrap_or(0.3), self.gait.knee_flip_stand_overlap);
        if !((0.1..0.6).contains(&sh) && (0.0..=0.9).contains(&so)) {
            return Err(format!(
                "gait.knee_flip_stand_height_m {sh}（0.1〜0.6 m）/ knee_flip_stand_overlap {so}（0〜0.9）が範囲外"
            ));
        }
        if !matches!(self.gait.knee_flip_reverse_style.as_str(), "roll" | "swing" | "slide") {
            return Err(format!(
                "gait.knee_flip_reverse_style = {:?} は roll / swing / slide のどれか",
                self.gait.knee_flip_reverse_style
            ));
        }
        let (lkp, lmax, lrate) = (
            self.gait.knee_flip_level_kp,
            self.gait.knee_flip_level_max_m,
            self.gait.knee_flip_level_rate_m_s,
        );
        if !((0.0..10.0).contains(&lkp) && (0.0..0.1).contains(&lmax) && (0.0..2.0).contains(&lrate)) {
            return Err(format!(
                "gait.knee_flip_level_kp {lkp}（0〜10）/ knee_flip_level_max_m {lmax}（0〜0.1 m）/ knee_flip_level_rate_m_s {lrate}（0〜2 m/s）が範囲外"
            ));
        }
        let (ov, ct) = (self.gait.knee_flip_reverse_overlap, self.gait.knee_flip_cop_tau_s);
        if !((0.0..=0.9).contains(&ov) && (0.0..10.0).contains(&ct)) {
            return Err(format!(
                "gait.knee_flip_reverse_overlap {ov}（0〜0.9）/ knee_flip_cop_tau_s {ct}（0〜10 s）が範囲外"
            ));
        }
        let pm = self.gait.knee_flip_probe_move_s;
        if !((0.0..0.05).contains(&pl) && (0.0..2.0).contains(&ph) && (0.1..3.0).contains(&pm) && pr <= 5) {
            return Err(format!(
                "gait.knee_flip_probe_lift_m {pl}（0〜0.05 m）/ knee_flip_probe_hold_s {ph}（0〜2 s）/ knee_flip_probe_rounds {pr}（0〜5）が範囲外"
            ));
        }
        if !(bk.iter().all(|k| k.is_finite() && *k >= 0.0 && *k < 1000.0)
            && bmax > 0.0
            && bmax < 0.2
            && brate > 0.0
            && brate < 5.0
            && (0.0..100.0).contains(&blpf)
            && bslpf > 0.0
            && bslpf < 100.0)
        {
            return Err(format!(
                "gait.knee_flip_balance_gains {bk:?}（0 以上）/ knee_flip_balance_max_m {bmax}（0〜0.2 m）/ knee_flip_balance_rate_m_s {brate}（0〜5 m/s）が範囲外"
            ));
        }
        if let Some(h) = self.gait.knee_flip_rest_height_m {
            if !(h > 0.0 && h.is_finite()) {
                return Err(format!("gait.knee_flip_rest_height_m = {h} は正の高さで"));
            }
        }
        if !(self.gait.knee_flip_shift_m >= 0.0 && self.gait.knee_flip_shift_m < 0.2) {
            return Err(format!("gait.knee_flip_shift_m = {} は 0〜0.2 m で", self.gait.knee_flip_shift_m));
        }
        let dm = self.control.keys_deadman_ms;
        if !(100..=5000).contains(&dm) {
            return Err(format!("control.keys_deadman_ms = {dm} は 100〜5000 ms で"));
        }
        let b = self.control.gravity_feedforward_blend_s;
        if !(b >= 0.0 && b < 5.0) {
            return Err(format!("control.gravity_feedforward_blend_s = {b} は 0〜5 s で（0 で無効）"));
        }
        let sc = self.control.gravity_feedforward_scale;
        if !(0.0..=1.5).contains(&sc) || !sc.is_finite() {
            return Err(format!(
                "control.gravity_feedforward_scale = {sc} は [0, 1.5] の範囲で書いてください（1.0 が自重どおり）"
            ));
        }
        if !self
            .name
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '-' || c == '_')
        {
            return Err(format!(
                "name {:?} に使えない文字があります。\
                 英数字と - _ だけにしてください（実行時のパスに入るため）",
                self.name
            ));
        }
        self.hardware.validate().map_err(|e| e.to_string())?;
        if self.control.rate_hz <= 0.0 {
            return Err("control.rate_hz は正の値が必要です".into());
        }
        if self.gait.stance_pose.is_some() && self.gait.stance_feet_body.is_some() {
            return Err("gait.stance_pose と gait.stance_feet_body は同時に書けません（基準姿勢の由来は 1 つ）".into());
        }
        // 制御周期がバス周期より速いと、同じ指令を 2 回送るだけで意味がない。
        if let Some(bus_hz) = self.hardware.max_control_rate_hz() {
        if self.control.rate_hz > bus_hz {
            return Err(format!(
                "control.rate_hz ({}) が legs.bus_rate_hz ({}) を超えています。\
                 バスが追いつかないので制御周期を落とすか、バス周期を上げてください",
                self.control.rate_hz, bus_hz
            ));
        }
        }
        // **チキンヘッドの相手は 1 本まで。** 2 本あるとどちらを動かすか
        // 決まらず、片方が黙って無視される。
        let heads = self.aux.iter().filter(|a| a.role == AuxRole::Head).count();
        if heads > 1 {
            return Err(format!("role = \"head\" の補助軸が {heads} 本あります。1 本までです"));
        }
        self.teleop.validate()?;
        self.wbc.validate()?;
        if self.gait.max_vx_m_s <= 0.0
            || self.gait.max_vy_m_s <= 0.0
            || self.gait.max_wz_rad_s <= 0.0
        {
            return Err("gait の速度上限は正の値が必要です".into());
        }
        // **傾きの報告は、意図して傾ける量より外側でしか意味を持たない。**
        // 指令どおり傾けただけで「転倒しかけ」と出ると、本当の転倒と
        // 区別が付かなくなり、そのうち誰も読まなくなる。省略時は導出値なので
        // この矛盾は起こらない。明示的に書いたときだけ突き合わせる。
        if let Some(v) = self.control.max_tilt_rad {
            if v < 0.0 {
                return Err("control.max_tilt_rad は 0 以上（0 で無効）".into());
            }
            if v > 0.0 && v <= self.gait.body_attitude_max_rad {
                return Err(format!(
                    "control.max_tilt_rad ({}) が gait.body_attitude_max_rad ({}) 以下です。\
                     指令どおり傾けただけで転倒と報告されるので、姿勢の上限より\
                     大きく取ってください",
                    v, self.gait.body_attitude_max_rad
                ));
            }
        }
        Ok(())
    }
}

/// 膝の曲がる向き。`quadruped_gait::KneePattern` に 1 対 1 で対応する。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum KneeShape {
    /// `<<` 4 脚とも後ろ向き。
    #[default]
    BothBack,
    /// `<>` 前が後ろ向き・後ろが前向き（哺乳類型）。
    MammalianForward,
    /// `><` 前が前向き・後ろが後ろ向き。
    MammalianReverse,
    /// `>>` 4 脚とも前向き。
    BothForward,
}

impl KneeShape {
    /// `<<` / `<>` / `><` / `>>`（前方が左）。
    pub fn label(self) -> &'static str {
        self.to_request().label()
    }
    pub fn to_request(self) -> misa_core::KneePatternRequest {
        use misa_core::KneePatternRequest as R;
        match self {
            KneeShape::BothBack => R::BothBack,
            KneeShape::MammalianForward => R::MammalianForward,
            KneeShape::MammalianReverse => R::MammalianReverse,
            KneeShape::BothForward => R::BothForward,
        }
    }
    pub fn from_request(r: misa_core::KneePatternRequest) -> Self {
        use misa_core::KneePatternRequest as R;
        match r {
            R::BothBack => KneeShape::BothBack,
            R::MammalianForward => KneeShape::MammalianForward,
            R::MammalianReverse => KneeShape::MammalianReverse,
            R::BothForward => KneeShape::BothForward,
        }
    }
    pub const ALL: [Self; 4] = [Self::BothBack, Self::MammalianForward, Self::MammalianReverse, Self::BothForward];
}

/// WBC（全身制御）の出力の出し方。
///
/// **1 回の QP の解 `(q̈, f_GRF, τ)` を、どの量にして実機へ出すか**という
/// 選択で、解そのものは 3 つとも同じ。τ をそのまま出すのが素直だが、
/// トルク制御はモータ側の電流ループとゲインの素性が要る。位置・速度は
/// q̈ を 1 回 / 2 回積分して参照にするので、**既存の位置制御の口をそのまま
/// 使いながら WBC の解を通せる**（実機へ持っていくときの中間段）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WbcOutput {
    /// τ をそのまま出す（[`misa_core::ControlMode::Torque`]）。
    ///
    /// **WBC 本来の出し方。** 接触力と姿勢が同じ QP の中で釣り合っている
    /// ので、位置・速度へ積分し直したときのような時間遅れが入らない。
    Torque,
    /// `q̇* = q̇ + q̈·dt` を出す（[`misa_core::ControlMode::Velocity`]）。
    Velocity,
    /// `q* = q + q̇·dt + ½·q̈·dt²` を出す（[`misa_core::ControlMode::Position`]）。
    ///
    /// **既定。** 実機で唯一実績のある口で、τ は `torque_ff_nm` に載せる
    /// だけなので、MIT を持つ機体では前置トルクとして効き、持たない機体
    /// では無視される。
    #[default]
    Position,
}

impl WbcOutput {
    pub fn label(self) -> &'static str {
        match self {
            WbcOutput::Torque => "トルク",
            WbcOutput::Velocity => "速度",
            WbcOutput::Position => "位置",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "torque" | "trq" => Some(WbcOutput::Torque),
            "velocity" | "vel" => Some(WbcOutput::Velocity),
            "position" | "pos" => Some(WbcOutput::Position),
            _ => None,
        }
    }
}

/// WBC（階層 QP による全身制御）の設定。
///
/// # 何を解いているのか
///
/// `quadruped_gait::wbc` の 3 優先度 HoQP に、毎周期
/// `x = [q̈ | f_GRF | τ]` を解かせる。優先度 0 は**物理の制約**（浮遊ベースの
/// 運動方程式・摩擦錐・トルク上限・立脚足が滑らないこと）、優先度 1 が
/// 胴体加速度と遊脚の追従、優先度 2 が接地力と重力補償トルクへの寄せ。
///
/// # 参照は歩容ではなくここで作る
///
/// **この機体の歩容（CHAMP 系）は MPC を持たない**ので、`predicted_grfs()` は
/// 常に `None`。したがって WBC が要る `a_base_des` と `f_grf_des` は
/// [`crate::wbc`] が自前で作る: 接地足は歩容の立脚フラグ、接地力は体重の
/// 静的配分、胴体加速度は IMU 姿勢への PD。**準静的な参照**なので、
/// 立位と低速の crawl では成立するが、跳ぶ・走る歩容には足りない。
/// MPC 歩容を入れたらここを差し替える（層は分けてある）。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct WbcConfig {
    /// **既定は無効。** 有効にすると脚 12 軸の指令が WBC の解に変わる。
    /// 実機でいきなり入れるものではないので、明示的に立てさせる。
    pub enabled: bool,
    /// 解をどの量にして出すか。
    pub output: WbcOutput,
    /// 接地摩擦係数。摩擦錐（優先度 0 の硬い制約）に入る。
    pub friction_mu: f64,
    /// 立脚と計画した足に要求する最小垂直力 [N]。
    ///
    /// 0 だと「押すだけ」の錐になり、3 点接地の計画を 2 点で満たす解が
    /// 通ってしまう。**硬い制約なので、1 脚あたりの実際の分担より十分
    /// 小さく取る**（大きいと着地の過渡で解なしになる）。
    pub f_min_stance_n: f64,
    /// モデルの `[joint.limit] effort` に掛ける係数。**軸ごとの比を保つ。**
    ///
    /// # なぜ係数なのか
    ///
    /// `.misa` の `effort` は**連続定格**（namiashi は hip / thigh 1.5、
    /// calf 2.205 N·m。減速比で割るとどちらもモータ軸 0.14〜0.15 N·m で、
    /// 同じ 1 個の数字が比で配られているのが分かる）。モータは瞬間的には
    /// それより出るので、WBC に連続定格を渡すと出せるはずの力を使わない。
    ///
    /// 絶対値で 1 本書くと軸ごとの比（calf は hip の 1.47 倍）が潰れるので、
    /// **係数で持つ**。`2.0` なら「瞬間は連続定格の 2 倍まで」。
    ///
    /// **namiashi の実機（LKMTech MG4005E-i10）は 24 V で瞬時 2.5 N·m**
    /// （減速機出力。連続定格 1.5 N·m）なので **1.667**。同梱の
    /// `robots/testquad.toml` に書いてある。
    ///
    /// **上げれば歩けるようになる、という話ではない**
    /// （[`crate::wbc`] の「トルク定格は前進速度を縛っていない」）。
    /// 上げるのは、飽和が原因で姿勢を戻せていないと分かったときだけ。
    pub torque_scale: f64,
    /// トルク上限の絶対値 [N·m]。`0` で無効。
    ///
    /// **モデル × [`Self::torque_scale`] より小さいときだけ効く（頭打ち）。**
    /// 実機の電流リミットや電源の都合をモデルより手前へ置きたいときに使う。
    /// ここを大きくしてもモデルの上には行かない — 上げるなら
    /// `torque_scale` のほう。
    pub max_torque_nm: f64,
    /// 軸種別のトルク定数 `[hip, thigh, calf]` [N·m/A]。**診断専用。**
    ///
    /// 指令には一切使わない。`sim` が実トルクを相電流に直して報告するための
    /// もので、**電源と電流リミットに対する余裕を実機の前に見る**のが目的。
    ///
    /// keel は hip / thigh が Robstride RS04（2.1 N·m/Arms）、calf が
    /// MyActuator X12-320（3.3 N·m/A）。**単位が揃っていない**（前者は正弦波
    /// 駆動の実効値）ので、ピークで比べるなら RS04 側を √2 倍すること。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub torque_constant_nm_per_a: Option<[f64; 3]>,
    /// 軸種別のトルク上限 `[hip, thigh, calf]` [N·m]。**脚 12 軸にだけ効く。**
    ///
    /// 指定すると [`Self::max_torque_nm`] より優先する（脚の軸のみ。補助軸は
    /// 従来どおり）。legged_control の `torqueLimitsTask` も 3 要素で読んで
    /// 4 脚に配る。
    ///
    /// # なぜ 1 つでは足りないか
    ///
    /// keel のモデルの定格は **calf 180 / hip・thigh 96 N·m**（比 1.875）で、
    /// **一律の 1 つに潰すとこの比が消える。** 立ち上げ用に 40 を入れると
    /// calf は定格の 22 %、hip / thigh は 42 % と、絞り方が軸で 2 倍違う。
    ///
    /// `torque_scale` なら比は保てるが、**あちらはシムのアクチュエータの
    /// 上限も一緒に動かす**（`SimOptions::torque_scale`）ので、指令だけを
    /// 絞りたいときに使うと交絡する。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_torque_nm_by_joint: Option<[f64; 3]>,
    /// **前置トルクが 1 秒あたり動いてよい量** [N·m/s]。`0` で無効。
    ///
    /// 安全ゲート（[`misa_core::AxisLimits::max_torque_rate_nm_s`]）へ
    /// そのまま渡る。**`[wbc]` に置いてあるが WBC 専用ではない** —
    /// `torque_ceiling` と同じく `wbc.enabled` に関係なく効くので、開ループ
    /// の重力補償（`control.gravity_feedforward`）にも掛かる。トルクの上限を
    /// 1 か所にまとめるためにここにある。
    ///
    /// # なぜ要るのか
    ///
    /// 絶対値の上限だけでは「1 周期で −40 → +40」が素通りする。階層 QP は
    /// **接地集合が変わる周期に 1 周期だけ矛盾した解**を返すことがあり
    /// （接地力の合計 0.1 N に対して胴体の角加速度 57 rad/s²）、keel では
    /// 踏み替えのたび（trot の半周期 0.2 s ごと）に τ が 145 N·m/周期
    /// = 29,000 N·m/s 跳んでいた。
    ///
    /// 解そのものを弾くのは [`Self::solution_check`] の仕事で、**こちらは
    /// それを抜けたものを受ける最後の砦**。両方入れること。
    ///
    /// # 決め方
    ///
    /// **「1 周期でその機体の立ち姿勢ぶんのトルクが変わってよいか」**で
    /// 考える。keel は膝に約 19.6 N·m 要るので、制御周期 5 ms なら
    /// `19.6 / 0.005 ≈ 4000`。機体の大きさで変わるので既定は無効。
    pub max_torque_rate_nm_s: f64,
    /// **WBC が入るときに前置トルクを 0 から満載まで上げる時間** [s]。`0` で無効（従来どおり）。
    ///
    /// WBC は歩容に入った周期（と実行中の要求で入れた周期）から解き始め、
    /// その周期に自重ぶんの τ_ff が丸ごと乗る。それまでの立ち姿勢は PD だけで
    /// 持っていて、kp が低い機体ほど自重で沈んでいるので、**入った瞬間に
    /// 胴が沈んだぶん持ち上がり、行き過ぎて揺れる**。[`Self::max_torque_rate_nm_s`]
    /// を下げても入りは鈍るが、歩いている間の踏み替えまで鈍って姿勢が崩れる。
    ///
    /// ここでは入った瞬間からこの時間をかけて τ_ff に 0 → 1 の倍率を線形に掛ける
    /// （足りないぶんは PD が持つので、沈んだ立ち姿勢から連続に渡る）。位置・
    /// インピーダンスの出力だけに効く — トルク出力は PD を持たないので倍率を
    /// 掛けない。抜けるときは従来どおり（τ_ff はその周期に消える）。範囲 [0, 5]。
    pub engage_ramp_s: f64,
    /// **遊脚の前置トルクの上限** [N·m]（脚の 3 軸それぞれ）。`0` で無効（従来どおり）。
    ///
    /// 遊脚が要るのは脚自身の重さと振りの加速ぶんだけで、MuJoCo の歩きでは
    /// 最大 27 N·m（立脚は 60 前後）。**解が遊脚に大きなトルクを出すと脚が
    /// 振り上がり、戻りで足先を床へ叩きつける**（実機で離地直後の遊脚に
    /// 157 N·m が出て、足先が 289 mm 跳ねた）。[`Self::max_torque_nm`] は
    /// 立脚に合わせた値なので、遊脚にはそれより狭い枠を別に掛ける。
    ///
    /// 離地・着地の瞬間に枠が階段状に変わらないよう、
    /// [`Self::swing_torque_ramp_s`] をかけて立脚の枠との間を移る。
    /// トルク出力では WBC の τ の部分だけに掛ける（関節 PD は含めない）。
    pub swing_max_torque_nm: f64,
    /// 遊脚の上限へ移る時間 [s]（離地で立脚の枠 → 遊脚の枠、着地で逆）。範囲 [0, 1]。
    pub swing_torque_ramp_s: f64,
    /// **検算に落ちた周期で、直前に採用した前置トルクを持つ時間** [s]。`0` で無効
    /// （従来どおり、その周期から重力補償トルクだけに落とす）。
    ///
    /// 解が捨てられるのは踏み替えの 1 周期が多く、そこで重力補償へ落とすと
    /// 立脚のトルクが一瞬抜けて、次に採用した周期で跳んで戻る。短い間は
    /// 直前の値を持つほうが連続になる。この時間を過ぎたら重力補償へ落とす。
    pub reject_hold_s: f64,
    /// **検算に落ち続けたら歩くのをやめる時間** [s]。`0` で無効。
    ///
    /// 連続でこの時間を超えたら、速度指令を 0 にして止まる（遊脚は着地を
    /// 待ってから止まる。指令が一度 0 に戻るまで歩き出さない）。
    pub reject_stop_s: f64,
    /// **解を採用する前に物理で検算するか。** 既定は有効。
    ///
    /// 階層 QP（HoQP）は優先度 0 の不等式を最小二乗で解くので、**拘束集合の
    /// ランクが変わる周期に「何も満たさない解」を返すことがある**。keel で
    /// 実測した壊れ方は、接地力の合計が 0.1 N（体重 523 N）なのに胴体の
    /// 角加速度が 57 rad/s²、というもの。運動方程式と矛盾している。
    ///
    /// 数値が有限かどうかだけでは捕まらない（NaN ではなく、**もっともらしい
    /// 桁の嘘**が出る）ので、接地力の合計を体重と突き合わせる。外れた周期は
    /// 解を捨てて**重力補償トルクだけ**に落とす（脱力よりは崩れない）。
    ///
    /// 検算が落ちるのは 1 周期だけのはずで、**続くなら設定かモデルが疑わしい**
    /// （接地フラグ・摩擦・トルク上限・質量）。
    pub solution_check: bool,
    /// 検算の下限。接地力の合計がこの倍率 × 体重を下回ったら解を捨てる。
    ///
    /// **立脚が 1 本でもあるときだけ見る。** 4 脚とも浮いていれば接地力 0 が
    /// 正しい。既定 0.2 は「体重の 2 割も支えていないのに立脚がある」を
    /// 異常と見る値で、keel の正常時は 0.91〜1.15 だった。
    pub check_grf_min_frac: f64,
    /// 検算の上限。既定 3.0（着地の衝撃で体重の 2 倍前後までは出る）。
    pub check_grf_max_frac: f64,
    /// **優先度 0 の等式が満たされたかのしきい値**（相対残差）。`0` で無効。
    ///
    /// `‖A·x − b‖ / ‖b‖` を解の後に測る。階層 LSQ は**不等式をスラックで
    /// 逃がす**ので、満たせなかったことは解の値を見ても分からない。等式
    /// （浮遊ベースの運動方程式と「立脚足は動かない」）の残差が、解が破綻
    /// したことの**唯一の直接証拠**になる。
    ///
    /// 接地力を体重と突き合わせる [`Self::check_grf_min_frac`] と違って、
    /// **機体にも質量にも重みにも依らない。** keel の実測では中央 4e-9、
    /// 99.9 % が 1.2e-6、壊れた周期だけ 1.9e-5 と 16 倍離れており、
    /// 1e-6 で接地力の検査とまったく同じ 2 周期を弾いた。
    ///
    /// **既定は無効。** 弾いた周期は重力補償へ落ちるので軌道が変わり、
    /// それが次の周期の残差を変える（測っただけの分布より弾く回数が増える）。
    /// 機体ごとに測って決めること。
    pub check_eom_residual: f64,
    /// **立脚の重みを 0/1 から連続へ変える時間** [s]。`0` で無効（従来どおり）。
    ///
    /// 離地の手前で 1 → 0、着地の直後に 0 → 1 へこの時間かけて動かす。
    /// 重みは摩擦錐の力の上限（`w · f_max`）と「立脚足は動かない」の行に
    /// 掛かるので、**優先度 0 のランクが 1 周期で飛ばなくなる。**
    ///
    /// # なぜ要るのか
    ///
    /// 0/1 で切り替えると、遊脚の「力は厳密に 0」という硬い等式が 1 周期で
    /// 現れたり消えたりする（1 脚あたり 3 行）。階層 QP は優先度 0 を最小
    /// 二乗で解くので、そこで**どの層も満たさない解**を返すことがある。
    /// keel の実測では踏み替えのたび（trot の半周期 0.2 s ごと）に出て、
    /// 接地力の合計 0.1 N（体重 523 N）に対して胴体の角加速度 57 rad/s²、
    /// 前置トルクが 145 N·m/周期 跳んだ。
    ///
    /// **予定表は歩容の位相時計から採る。** MPC の窓でも同じことはできるが、
    /// あちらは 30 ms 刻みで制御周期 5 ms を解像できず、CHAMP には無い。
    ///
    /// 制御周期の数倍を目安に。200 Hz なら 0.02 s で 4 周期。
    pub contact_ramp_s: f64,
    /// 歩容ごとの傾斜 (s)。指定が無ければ [`Self::contact_ramp_s`]。
    ///
    /// **歩容で効きが逆になる。** hayaashi の MuJoCo 実測（20 s、棄却率と
    /// 到達距離）:
    ///
    /// | 傾斜 | trot | walk | crawl |
    /// |---|---|---|---|
    /// | 0 | +1.958 m / 2.5 % | +0.927 / 2.5 % | **+0.959 / 1.5 %** |
    /// | 0.005 | +2.032 / 0.1 % | +1.038 / 0.0 % | +0.673 / 0.2 % |
    /// | 0.02 | **+2.069 / 0.1 %** | +0.988 / 0.1 % | +0.673 / 1.0 % |
    ///
    /// 2 脚支持の trot と walk は棄却も距離も良くなるが、**crawl は 3 割
    /// 落ちる**。長さを変えても戻らないので、傾斜そのものが 3 脚支持と
    /// 相性が悪い（荷重配分が過決定で、重みを動かすと配り方が変わる）。
    /// だから歩容ごとに持つ。
    #[serde(default)]
    pub crawl_contact_ramp_s: Option<f64>,
    #[serde(default)]
    pub walk_contact_ramp_s: Option<f64>,
    #[serde(default)]
    pub trot_contact_ramp_s: Option<f64>,
    /// 重み 1 のときの 1 足あたりの鉛直力の上限。体重に対する倍率。
    ///
    /// **[`Self::contact_ramp_s`] が効くのはこの上限があるから。** 重み w の
    /// 足は `w × この倍率 × 体重` までしか踏めない。既定 2.0。
    pub contact_force_cap_frac: f64,
    /// 遊脚の**直交空間** PD ゲイン。単位は 1/s² と 1/s で、**足先の位置
    /// 誤差 [m] に掛かる**（関節角ではない）。
    ///
    /// legged_control の `formulateSwingLegTask` と同じ形:
    ///
    /// ```text
    ///   J_足 · q̈ = kp·(p* − p) + kd·(ṗ* − ṗ) − J̇·v
    /// ```
    ///
    /// **関節空間の PD ではないので桁が違う。** legged_control の既定は
    /// 350 / 37（ζ ≈ 1.0）で、そのまま使っている。関節空間で書くと脚の
    /// 姿勢によってヤコビアンのぶん効きが変わり、伸び切った脚で効かなく
    /// なる — 直交空間なら足先で一定。
    pub swing_kp: f64,
    pub swing_kd: f64,
    /// 補助軸（腕）の**関節空間** PD ゲイン。
    ///
    /// 腕は足ではないので直交空間のタスクが書けない。実機では位置で
    /// 保持されているので、WBC にも「そこに留まる」と関節空間で伝える。
    pub aux_kp: f64,
    pub aux_kd: f64,
    /// τ と一緒に出す関節 PD のゲイン [N·m/rad, N·m·s/rad]。
    /// **`output = "torque"` のときだけ効く。**
    ///
    /// # なぜ純粋なトルクではないのか
    ///
    /// legged_control は `setCommand(pos_des, vel_des, kp=5, kd=3, torque)`
    /// で、**トルクに弱い関節 PD を添えて**出す（hybrid joint）。WBC が出す
    /// のは加速度であって位置ではなく、位置の誤差を戻す積分器がどこにも
    /// 無いので、τ だけだとモデル誤差のぶん関節がずれ続ける。この PD が
    /// その錨になる。
    ///
    /// **位置サーボのゲインとは桁が違う**（あちらは 60〜300）。強くすると
    /// PD が主役になって WBC の解が埋もれる。
    ///
    /// LKMTech は MIT を持たないので、**ホスト側で足して 1 本のトルクに
    /// してから出す**（`τ = τ_WBC + kp·(q*−q) + kd·(q̇*−q̇)`）。
    /// 両方 0 にすれば純粋なトルクになる。
    ///
    /// # `joint_kd` は legged_control の 3 をそのまま使ってはいけない
    ///
    /// あちらの kd=3 は**モータ内 2.5 kHz** の PD のもの。ここは制御周期
    /// （200 Hz）で回るホスト側の PD なので、脚リンクの慣性（1e-3 kg·m²
    /// 程度）に対して kd·dt/I が 2 を超えて**離散の微分項が発振する**。
    /// 実測（MuJoCo、立ち止まり）: kd=3 では起動した最初の周期から τ が
    /// ±18 N·m で毎周期符号を替え、上限で削られた結果として胴体が 0.20 →
    /// 0.03 m まで沈んだ。kd=0.3 以下なら τ_WBC が Plant の実トルクと
    /// 一致して 0.200 m に立つ。5 走行の平均追従率は kd=0 で 1.21（横ずれ
    /// 0.83 m・ヨー 4.8°）、kd=0.3 で 1.18（0.46 m・0.4°）、kd=1.0 で 0.96
    /// （ヨー −44°）。**既定は 0.3。** モータ側に PD がある機体（MIT モード）
    /// で初めて 3 に戻せる。
    pub joint_kp: f64,
    pub joint_kd: f64,
    /// 立脚の関節空間 PD ゲイン。**既定は 0（＝タスクを置かない）。**
    ///
    /// legged_control は立脚に関節タスクを置かない（遊脚だけ）。接地拘束の
    /// 下では胴体の加速度を決めれば立脚の関節加速度も決まるので、ここへ
    /// タスクを置くと `base_accel` と同じ自由度を取り合うことになる。
    ///
    ///
    /// # `base_accel` と同じ自由度を取り合っていること
    ///
    /// 4 脚接地のとき、足が滑らないという制約（優先度 0、12 式）は脚 12
    /// 関節と胴体 6 自由度を結び付ける。したがって**胴体の加速度を決めれば
    /// 立脚の関節加速度も決まる**（自由度が重なっている）。立脚に関節
    /// タスクを置くと、`base_accel` と同じ 6 自由度を別の言葉で取り合う
    /// ことになり、勝つのは重みの大きいほう。
    ///
    /// **どちらか一方では足りない**（MuJoCo の LinearCrawl・16 秒・
    /// 前進 0.05 で実測）:
    ///
    /// | 立脚タスク | 関節重み / 胴体重み | 進む量 |
    /// |---|---|---|
    /// | 無し | — / 200 | +0.078 m |
    /// | 60 / 6 | 20 / 200 | +0.123 m |
    /// | **60 / 6** | **200 / 50** | **+0.315 m** |
    /// | 200 / 20 | 400 / 20 | +0.283 m（ヨーが −36°へ流れる）|
    ///
    /// 胴体側だけだと「支えるが進まない」（前へ送るには接地力で胴体を
    /// 加速するしかなく、この機体のトルク定格では足りない）。関節側だけを
    /// 強くすると姿勢を戻す力が消えてヨーが流れる。既定はその中間。
    pub stance_kp: f64,
    pub stance_kd: f64,
    /// 胴体姿勢（roll / pitch）の PD ゲイン。`a_base_des` の角加速度に入る。
    pub attitude_kp: f64,
    pub attitude_kd: f64,
    /// ヨーの PD ゲイン。**別に持つのは効き方が違うから**で、roll/pitch は
    /// 転倒に直結するが yaw は向きが変わるだけ。既定は弱い。
    pub yaw_kp: f64,
    pub yaw_kd: f64,
    /// 胴体高さの比例ゲイン。`a_base_des` の並進 z に入る。
    pub height_kp: f64,
    pub height_kd: f64,
    /// **支持多角形に対する胴体の水平位置**の比例ゲイン。
    ///
    /// # なぜ水平位置に帰還が要るか
    ///
    /// crawl は 1 本ずつ脚を上げるので、支持は 3 点になる。倒れないため
    /// には胴体（重心）が支持三角形の内側へ寄っている必要があり、CHAMP は
    /// それを**足の置き場所**で作る — 位置制御なら脚が動けば胴体も付いて
    /// くるので、それで足りる。トルク制御ではそうならない: 胴体は接地力で
    /// しか動かず、「寄れ」と言わなければ寄らない。実際、これが無いと
    /// MuJoCo の crawl で最初の遊脚が上がった瞬間に横へ倒れた。
    ///
    /// 誤差は**歩容の計画した足位置と実測の足位置の差**として測る（接地足
    /// の平均）。世界座標の絶対位置は測れないが、支持足に対する相対位置は
    /// 測れて、balance に効くのはそちらだけ。
    pub position_kp: f64,
    /// 胴体の並進速度を寄せるゲイン [1/s]。水平は速度指令へ、鉛直は 0 へ。
    /// 速度は接地足の FK から測る（脚オドメトリ）。
    pub velocity_kd: f64,
    /// 機体質量 [kg]。`0` ならモデルのリンク質量の総和を使う。
    /// 接地力の静的配分（`m·g / 立脚数`）に効く。
    pub mass_kg: f64,
    /// 優先度 1 の 2 つのタスクの重み。**胴体姿勢と関節追従の綱引き。**
    ///
    /// `joint_track` は**遊脚の直交空間タスクと補助軸の関節タスク**の重み。
    ///
    /// **効くのは比だけ。** legged_control は優先度の中で重みを付けない
    /// （どのタスクも 1）。MuJoCo の trot（前進 0.80、トルク出力）で振ると:
    ///
    /// | base_accel / joint_track | 進む量 | ヨーのずれ |
    /// |---|---|---|
    /// | 200 / 1 | +1.94 m | +102° |
    /// | 200 / 20 | +0.62 m | +107° |
    /// | 200 / 200 | +4.36 m | +8.0° |
    /// | **50 / 200（既定）** | +4.07 m | +42.6° |
    /// | 1 / 1 | +3.32 m | +16.0° |
    ///
    /// **片方だけを強くすると、もう片方が担っていた自由度が投げ出される。**
    /// trot だけなら 200/200 が最良だが、walk と crawl では落ちる（6 条件の
    /// 合計で 50/200 が上）。**この値は歩容と速度に依るので、詰めるときは
    /// 1 条件で決めないこと。**
    pub weight_base_accel: f64,
    pub weight_joint_track: f64,
    /// 優先度 2 の重み。接地力を参照へ寄せる強さと、τ を重力補償値へ
    /// 寄せる強さ（`τ ≈ 0` の退化解を止める錨）。
    pub weight_contact_force: f64,
    pub weight_tau_gravity: f64,
    /// **参照に積む関節加速度**の頭打ち [rad/s²]。`0` で無効。
    ///
    /// 位置・速度出力は WBC の `q̈` を 1 周期ぶん積んで参照にする。MPC の
    /// 参照では姿勢が崩れ始めた瞬間に `q̈` が 600 rad/s² 級になり、速度
    /// 出力ではそれが 3 rad/s の跳びとして脚に出る。**トルク出力には
    /// 掛からない**（あちらが出すのは τ で、q̈ は参照にしか使わない）。
    pub max_joint_accel: f64,
    /// `a_base_des` の頭打ち。並進 [m/s²] と角 [rad/s²]。`0` で無効。
    ///
    /// # なぜ要るか
    ///
    /// **機械が出せない加速度を要求しても、QP はほかのタスクを犠牲にする
    /// だけ。** MPC の角加速度は `α = I⁻¹·(Σr×f − ω×Iω)` で作られるが、
    /// namiashi の慣性は `diag(0.008, 0.034, 0.034) kg·m²` と小さいので、
    /// 姿勢が崩れ始めると 600 rad/s² といった値がすぐ出る。それを 1 周期
    /// 積分して速度指令にすると 3 rad/s の跳びになり、速度出力では脚が
    /// そのまま飛ぶ（実測で MuJoCo の trot が後ろへ 1 m 走った）。
    ///
    /// 既定は namiashi で出せる範囲から: 並進は摩擦（μ=0.7）で 7 m/s²
    /// 前後、角は接地力の付け替えで作れるピッチが 100 rad/s² 前後。
    pub max_base_accel_lin: f64,
    pub max_base_accel_ang: f64,
    /// 実測の接地で歩容の立脚フラグを上書きするか。**既定は無効。**
    ///
    /// # なぜ既定で無効なのか
    ///
    /// 考え方は正しい — WBC の「立脚足が滑らない」は硬い制約なので、着地が
    /// 計画より早い相を渡せないと trot は壊れる（articara の WBC 検証も
    /// `ContactDrivenPhase` で同じことをしている）。
    ///
    /// **足りなかったのは力の閾値。** あちらは 5 N を超えたときだけ立脚へ
    /// 倒すが、[`misa_core::Observation::contacts`] は真偽値しか持たないので、
    /// 幾何の接触をそのまま入れると遊脚がかすっただけでも立脚に倒れた
    /// （MuJoCo の trot で進む量 9.50 → 8.43 m、ヨー 29° → 61°）。
    /// 2026-09-06 から MuJoCo の Plant は [`Self::contact_force_threshold_n`]
    /// で切った真偽値を報告するので、この問題は無い。既定が無効なのは、
    /// 実機に足裏センサが無く（`None` が並んで計画がそのまま通る）、
    /// sim と実機で挙動を揃えるため。
    pub use_measured_contact: bool,
    /// 足を接地と報告する垂直力の閾値 [N]。**力を測れる Plant（MuJoCo）
    /// だけが使う。** articara の `ContactDrivenPhase` と同じ 5 N。
    pub contact_force_threshold_n: f64,
    /// MPC の接地力の予測を鈍らせる係数（`鈍 = α·新 + (1−α)·前`）。
    /// `1.0` で鈍らせない。**MPC 歩容のときだけ効く。**
    ///
    /// QP は広い零空間から周期ごとに少しずつ違う最適解を拾うので、生のまま
    /// 参照にすると接地力のタスクが震える（articara の実測で 13 → 68 →
    /// 47 N）。鈍らせるのは**参照だけ**で、τ の前置きに使う生の値には
    /// 触らない。
    pub grf_smoothing: f64,
    /// QP の warm start の重み。0 で毎周期コールドスタート。
    ///
    /// 解の空間が広いので、何もしないと同じ姿勢でも周期ごとに違う解を
    /// 拾って指令が震える。`1e-3` 付近から。
    pub prox_weight: f64,
    /// 速度出力で位置誤差を潰す比例ゲイン [1/s]。
    ///
    /// **速度指令だけでは関節位置が漂う。** 速度制御は位置のループを
    /// 持たないので、モデル誤差と外乱のぶんだけ積分されて歩容の目標から
    /// 離れていく。`q̇* = q̇_計画 + q̈·dt + kp·(q_計画 − q_実測)` の kp。
    /// 位置・トルク出力では使わない。
    pub velocity_track_kp: f64,
    /// 遊脚の**加速度誤差積分**（Grandia 2022 式 39–40）のゲイン
    /// [N·m·s/rad]。**0 で無効（既定）。`output = "torque"` のときだけ効く。**
    ///
    /// WBC は加速度 q̈ を出すが、モデル誤差・摩擦のぶん脚は解いた通りに
    /// 加速しない。離地の瞬間の q̇ に WBC の q̈ を積んだ「解通りなら今こう
    /// 動いているはず」の速度と実測との差にゲインを掛けて τ に足す:
    ///
    /// ```text
    ///   τ_i += -K · (q̇_i − q̇_i(t_sw) − ∫_{t_sw}^{t} q̈_i,wbc dt)
    /// ```
    ///
    /// 遊脚だけ・離地でリセット・飽和付き。立脚には置かない（接地拘束の
    /// 下で速度を追わせると接地力と喧嘩する）。
    pub swing_accel_integral_k: f64,
    /// 上の項の飽和 [N·m]。積分なので外れ値を溜め込む。0.5 N·m は hip の
    /// 定格 1.5 の 1/3。
    pub swing_accel_integral_sat_nm: f64,
}

impl Default for WbcConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            output: WbcOutput::default(),
            friction_mu: 0.7,
            f_min_stance_n: 0.5,
            torque_scale: 1.0,
            max_torque_nm: 0.0,
            torque_constant_nm_per_a: None,
            max_torque_nm_by_joint: None,
            max_torque_rate_nm_s: 0.0,
            engage_ramp_s: 0.0,
            swing_max_torque_nm: 0.0,
            swing_torque_ramp_s: 0.05,
            reject_hold_s: 0.0,
            reject_stop_s: 0.0,
            solution_check: true,
            check_grf_min_frac: 0.2,
            check_grf_max_frac: 3.0,
            check_eom_residual: 0.0,
            contact_ramp_s: 0.0,
            crawl_contact_ramp_s: None,
            walk_contact_ramp_s: None,
            trot_contact_ramp_s: None,
            contact_force_cap_frac: 2.0,
            swing_kp: 350.0,
            swing_kd: 37.0,
            aux_kp: 100.0,
            aux_kd: 10.0,
            joint_kp: 5.0,
            joint_kd: 0.3,
            stance_kp: 0.0,
            stance_kd: 0.0,
            attitude_kp: 60.0,
            attitude_kd: 8.0,
            yaw_kp: 10.0,
            yaw_kd: 2.0,
            height_kp: 100.0,
            height_kd: 20.0,
            position_kp: 100.0,
            velocity_kd: 10.0,
            mass_kg: 0.0,
            weight_base_accel: 50.0,
            weight_joint_track: 200.0,
            weight_contact_force: 5.0,
            weight_tau_gravity: 5.0,
            max_joint_accel: 200.0,
            max_base_accel_lin: 10.0,
            max_base_accel_ang: 100.0,
            use_measured_contact: false,
            contact_force_threshold_n: 5.0,
            grf_smoothing: 0.3,
            prox_weight: 1e-3,
            velocity_track_kp: 20.0,
            swing_accel_integral_k: 0.0,
            swing_accel_integral_sat_nm: 0.5,
        }
    }
}

impl GaitTuning {
    /// 実行中に上書きする周期の上限 [s]（[`Self::max_cycle_s`]）。
    pub fn tune_cycle_max_s(&self) -> f64 {
        self.max_cycle_s.unwrap_or_else(|| {
            [self.crawl_cycle_s, self.walk_cycle_s, self.trot_cycle_s]
                .into_iter()
                .flatten()
                .fold(misa_core::GaitTune::CYCLE_S.1, f64::max)
        })
    }

    /// **その方式が使う 1 段の時間** [s]。
    ///
    /// 方式ごとに別の欄を持つので、**読む所と書く所がずれると
    /// 「`=` / `-` を押しても変わらない」になる**（pitch 専用の欄を足した
    /// ときに実際そうなった）。resolver はここだけにする。
    pub fn knee_flip_phase_for(&self, style: KneeFlipStyle) -> f64 {
        match style {
            KneeFlipStyle::Stand => self.knee_flip_stand_phase_s,
            KneeFlipStyle::Pitch if self.knee_flip_pitch_phase_s > 0.0 => {
                self.knee_flip_pitch_phase_s
            }
            _ => self.knee_flip_phase_s,
        }
    }

    /// その方式が使う 1 段の時間を書き換える（`=` / `-` と `SetKneePattern`）。
    pub fn set_knee_flip_phase_for(&mut self, style: KneeFlipStyle, s: f64) {
        match style {
            KneeFlipStyle::Stand => self.knee_flip_stand_phase_s = s,
            // **pitch は専用の欄に書く。** 0 のままだと共通値に落ちるので、
            // 触った時点でそちらを使うようにする。
            KneeFlipStyle::Pitch => self.knee_flip_pitch_phase_s = s,
            _ => self.knee_flip_phase_s = s,
        }
    }
}

impl WbcConfig {
    /// この歩容で使う接地の傾斜 (s)。歩容ごとの指定が無ければ
    /// [`Self::contact_ramp_s`]（歩容によって効きが逆になる理由はそちら）。
    pub fn contact_ramp_for(&self, gait: misa_core::GaitSelect) -> f64 {
        let per = match gait {
            misa_core::GaitSelect::Crawl => self.crawl_contact_ramp_s,
            misa_core::GaitSelect::Walk => self.walk_contact_ramp_s,
            misa_core::GaitSelect::Trot => self.trot_contact_ramp_s,
        };
        per.unwrap_or(self.contact_ramp_s)
    }

    /// その軸のトルク上限 [N·m]。`declared` はモデルの `effort`。
    ///
    /// **モデル × 係数を、絶対値の上限で頭打ちにする。** どちらも無ければ
    /// `0`（＝制限しない）で、[`crate::wbc::WbcLayer::new`] はそれを拒む。
    pub fn torque_ceiling(&self, declared: f64) -> f64 {
        self.torque_ceiling_with(declared, self.max_torque_nm)
    }

    /// 関節名つきの版。脚の軸なら [`Self::max_torque_nm_by_joint`] を使う。
    pub fn torque_ceiling_for(&self, declared: f64, joint_name: &str) -> f64 {
        let cap = self
            .max_torque_nm_by_joint
            .zip(misa_hal::joint::lookup(joint_name))
            .map(|(by_joint, (_, k))| by_joint[k])
            .unwrap_or(self.max_torque_nm);
        self.torque_ceiling_with(declared, cap)
    }

    fn torque_ceiling_with(&self, declared: f64, cap: f64) -> f64 {
        let scaled = declared * self.torque_scale;
        match (scaled > 0.0, cap > 0.0) {
            (true, true) => scaled.min(cap),
            (true, false) => scaled,
            (false, true) => cap,
            (false, false) => 0.0,
        }
    }

    pub fn validate(&self) -> Result<(), String> {
        if !self.enabled {
            return Ok(());
        }
        if let Some(v) = self.max_torque_nm_by_joint {
            if v.iter().any(|x| *x < 0.0) {
                return Err("wbc.max_torque_nm_by_joint に負の値があります".into());
            }
        }
        if self.friction_mu <= 0.0 {
            return Err("wbc.friction_mu は正の値が必要です".into());
        }
        if self.f_min_stance_n < 0.0 {
            return Err("wbc.f_min_stance_n は 0 以上が必要です".into());
        }
        if self.max_joint_accel < 0.0 {
            return Err("wbc.max_joint_accel は 0 以上が必要です".into());
        }
        if self.max_base_accel_lin < 0.0 || self.max_base_accel_ang < 0.0 {
            return Err("wbc.max_base_accel_* は 0 以上が必要です".into());
        }
        if !(0.0..=1.0).contains(&self.grf_smoothing) {
            return Err("wbc.grf_smoothing は 0〜1 が必要です".into());
        }
        if self.torque_scale <= 0.0 {
            return Err("wbc.torque_scale は正の値が必要です".into());
        }
        if self.mass_kg < 0.0 {
            return Err("wbc.mass_kg は 0 以上が必要です（0 ならモデルから取ります）".into());
        }
        if self.velocity_track_kp < 0.0 {
            return Err("wbc.velocity_track_kp は 0 以上が必要です".into());
        }
        if !(0.0..=5.0).contains(&self.engage_ramp_s) {
            return Err(format!("wbc.engage_ramp_s = {} は 0〜5 s で（0 で無効）", self.engage_ramp_s));
        }
        if !(self.swing_max_torque_nm >= 0.0) {
            return Err(format!("wbc.swing_max_torque_nm = {} は 0 以上で（0 で無効）", self.swing_max_torque_nm));
        }
        if !(0.0..=1.0).contains(&self.swing_torque_ramp_s) {
            return Err(format!("wbc.swing_torque_ramp_s = {} は 0〜1 s で", self.swing_torque_ramp_s));
        }
        if !(0.0..=1.0).contains(&self.reject_hold_s) || !(0.0..=5.0).contains(&self.reject_stop_s) {
            return Err(format!(
                "wbc.reject_hold_s = {} は 0〜1 s、wbc.reject_stop_s = {} は 0〜5 s で（0 で無効）",
                self.reject_hold_s, self.reject_stop_s
            ));
        }
        Ok(())
    }
}

/// どの歩容コントローラを使うか。**歩容の型（Crawl / Walk / Trot、＝踏み
/// 替えの並び）とは別の軸**で、そちらはプロポの CH6 が選ぶ。
///
/// | | 接地力の予測 | 観測 | 備考 |
/// |---|---|---|---|
/// | `champ` | 無し | 見ない | 既定。開ループの運動学 |
/// | `linear_crawl` | 無し | 見ない | 胴体を +X 直線に載せる。**横移動と旋回を受け付けない** |
/// | `mpc` | SRBD | 速度 | 胴体を 1 剛体と見た MPC |
/// | `centroidal` | 重心 SRBD | 速度 | 重心のずれと慣性を持つ版 |
///
/// **MPC 系は `predicted_grfs()` を出す**ので、WBC の参照が準静的な自前の
/// ものから MPC の予測に変わる（[`crate::wbc`]）。そこが入る唯一の効き目で、
/// WBC を無効にしたまま MPC を選んでも、接地力の予測は前置トルクにしか
/// 使われない。
/// 脚ごとの足先位置（胴体座標 [m]）。[`GaitTuning::stance_feet_body`]。
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct StanceFeet {
    pub fl: [f64; 3],
    pub fr: [f64; 3],
    pub rl: [f64; 3],
    pub rr: [f64; 3],
}

impl StanceFeet {
    pub fn as_array(&self) -> [[f64; 3]; 4] {
        [self.fl, self.fr, self.rl, self.rr]
    }
}

/// 胴体の状態推定の方式。[`GaitTuning::estimator`]。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EstimatorKind {
    #[default]
    LegOdometry,
    Kalman,
}

/// 位置保持（`Intent::hold_position`）のしかた。[`GaitTuning::hold_mode`]。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HoldMode {
    /// 始めた時点の位置と向きに留まる（操縦の速度より優先）。
    #[default]
    Position,
    /// 始めた時点の位置と向きを通る直線の上を、操縦の前後の速さで歩く。
    ///
    /// **横ずれは歩容の中心で測る。** crawl の重心移動（`crawl_com_shift`）は
    /// 胴体だけを左右へ寄せるので、胴体の位置そのものを直線へ引くと寄せる
    /// 動きと喧嘩する。寄せているぶんを引いた点（足の並びの中心）を見る。
    /// **前後の指令が 0 のあいだは何もしない**（止まっているときに足踏みで
    /// 直しに行かない）。
    Line,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GaitControllerKind {
    /// **既定。** `crawl_use_linear` の従来どおりの解釈（Crawl だけ
    /// `LinearCrawl`、ほかは CHAMP）。
    #[default]
    Auto,
    Champ,
    LinearCrawl,
    Mpc,
    Centroidal,
}

impl GaitControllerKind {
    pub fn label(self) -> &'static str {
        match self {
            GaitControllerKind::Auto => "自動",
            GaitControllerKind::Champ => "CHAMP",
            GaitControllerKind::LinearCrawl => "LinearCrawl",
            GaitControllerKind::Mpc => "MPC (SRBD)",
            GaitControllerKind::Centroidal => "MPC (重心)",
        }
    }

    /// 接地力の予測を出すか。**WBC の参照がこれで変わる。**
    pub fn has_mpc(self) -> bool {
        matches!(self, GaitControllerKind::Mpc | GaitControllerKind::Centroidal)
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "auto" => Some(GaitControllerKind::Auto),
            "champ" => Some(GaitControllerKind::Champ),
            "linear_crawl" | "linear" => Some(GaitControllerKind::LinearCrawl),
            "mpc" | "srbd" => Some(GaitControllerKind::Mpc),
            "centroidal" => Some(GaitControllerKind::Centroidal),
            _ => None,
        }
    }
}

/// **開ループの重力補償。** WBC を使わずに、計画上の目標角と接地だけから
/// 前置トルクを作って指令に添える（MIT の τ_ff、シムの位置制御の前置）。
///
/// 実測は一切見ない — 関節角も IMU も脚オドメトリも入らないので、
/// ホスト側に帰還ループは増えない。`[wbc]` の位置出力との違いはそこ
/// （あちらは胴体の姿勢・高さ・速度の PD が τ_ff に乗る）。
///
/// MIT の kp が低い機体（hayaashi は calf が kp 500 / kd 5 まで）で、PD だけでは
/// 自重を持てずに沈む・後退するときの最初の一手。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GravityFeedforward {
    /// 前置なし（従来どおり）。
    #[default]
    Off,
    /// 脚リンクの重力だけ（胴体を固定した RNEA）。体重は PD が持つ。
    Legs,
    /// 脚の重力 + 体重を計画上の接地脚に等分した接地力（`τ = τ_g − Jᵀ f`）。
    /// 胴体は水平と仮定する（開ループなので IMU は見ない）。
    Full,
}

impl GravityFeedforward {
    pub fn label(&self) -> &'static str {
        match self {
            Self::Off => "off",
            Self::Legs => "脚の重力のみ",
            Self::Full => "脚の重力 + 体重の配分",
        }
    }
    pub fn is_on(&self) -> bool {
        *self != Self::Off
    }
    pub fn with_weight(&self) -> bool {
        *self == Self::Full
    }
}

/// 脚の関節名の型（`control.leg_joint_names`）。`{leg}` が `FL` / `FR` / `RL` / `RR` に
/// 置き換わる。既定は従来の `{leg}_hip_joint` / `{leg}_thigh_joint` / `{leg}_calf_joint`。
///
/// ```toml
/// [control.leg_joint_names]   # hip ヨーの脚の例（URDF の名前のまま）
/// hip = "{leg}_hip_yaw_joint"
/// thigh = "{leg}_thigh_pitch_joint"
/// calf = "{leg}_calf_pitch_joint"
/// ```
///
/// 起動時に [`misa_hal::joint::set_joint_names`] へ渡り、プロセスの表になる。
/// モデルの脚の鎖（足先から辿った 3 関節）とは
/// [`crate::robot::load_from_config`] が突き合わせる — 違えば起動しない。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LegJointNames {
    #[serde(default = "default_hip_joint_name")]
    pub hip: String,
    #[serde(default = "default_thigh_joint_name")]
    pub thigh: String,
    #[serde(default = "default_calf_joint_name")]
    pub calf: String,
}

fn default_hip_joint_name() -> String {
    "{leg}_hip_joint".into()
}
fn default_thigh_joint_name() -> String {
    "{leg}_thigh_joint".into()
}
fn default_calf_joint_name() -> String {
    "{leg}_calf_joint".into()
}

impl Default for LegJointNames {
    fn default() -> Self {
        Self { hip: default_hip_joint_name(), thigh: default_thigh_joint_name(), calf: default_calf_joint_name() }
    }
}

impl LegJointNames {
    fn is_default(&self) -> bool {
        *self == Self::default()
    }

    /// `[leg][kind]` の 12 個（FL, FR, RL, RR × hip, thigh, calf）。
    pub fn resolve(&self) -> [[String; 3]; 4] {
        misa_hal::joint::LegSlot::ALL.map(|leg| {
            [&self.hip, &self.thigh, &self.calf].map(|t| t.replace("{leg}", leg.prefix()))
        })
    }

    fn validate(&self) -> Result<(), String> {
        for (kind, t) in [("hip", &self.hip), ("thigh", &self.thigh), ("calf", &self.calf)] {
            if !t.contains("{leg}") {
                return Err(format!(
                    "control.leg_joint_names.{kind} = {t:?} に {{leg}} がありません（FL / FR / RL / RR に置き換わる所）"
                ));
            }
        }
        Ok(())
    }
}

/// 制御ループ全体の設定。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ControlConfig {
    /// 脚の関節名（[`LegJointNames`]）。省略時は従来の名前。
    #[serde(default, skip_serializing_if = "LegJointNames::is_default")]
    pub leg_joint_names: LegJointNames,
    /// 開ループの重力補償（[`GravityFeedforward`]）。既定 off。
    /// WBC が有効なあいだは WBC の解が優先され、こちらは使われない。
    #[serde(default)]
    pub gravity_feedforward: GravityFeedforward,
    /// 重力補償の前置トルクに掛ける倍率。既定 1.0。**実機で段階的に入れる用**
    /// （0.25 → 0.5 → 0.75 → 1.0。1 未満なら足りないぶんを PD が持つので、
    /// 従来の挙動との間を連続に渡れる）。0 なら off と同じ。1 を超える値は
    /// 自重より強く押す — 検証以外では使わない。範囲 [0, 1.5]。
    #[serde(default = "default_gravity_feedforward_scale")]
    pub gravity_feedforward_scale: f64,
    /// `run --pilot keys` のデッドマン [ms]。キーがこれだけ来なければ速度を 0 に
    /// 落とす（モードと姿勢は触らない）。既定 1000。
    ///
    /// **端末のオートリピートより長くすること。** リピートは「最初の 1 回だけ
    /// 遅れて、あとは速い」（X11 の既定は 660 ms 待ってから 25 Hz、Linux の
    /// コンソールは 250 ms から 30 Hz）。デッドマンがこの最初の待ちより短いと、
    /// キーを押し続けているのに一度速度が 0 に落ちて上がり直す = **脈動する**
    /// （2026-09-16 の実機で発生）。人が連打して歩かせるときも、連打の間隔より
    /// 短いと同じことが起きる。
    ///
    /// 短いほど安全側（手を離してから止まるまでが速い）。落ちたことは WARN で
    /// 1 回ずつ出るので、脈動したらログを見る。
    #[serde(default = "default_keys_deadman_ms")]
    pub keys_deadman_ms: u64,
    /// 前置トルクの接地の重みを鈍らせる時間 [s]。既定 0.1。
    ///
    /// 前置トルクは**計画上の接地**に体重を配る。0/1 で切り替えると、脚が
    /// 離地・着地するたびに τ_ff が階段状に変わる（keel の trot で 1 周期に
    /// 41 N·m。歩容の出入りでも 0 ↔ 満載で同じ段差になり、実機では「ビクン」と
    /// なる。2026-09-14）。ここで脚ごとの重みを 0 → 1 に鈍らせて、配分を
    /// 連続にする。0 で無効（従来どおりの階段）。
    ///
    /// **長くすると効きが遅れる。** trot 0.4 s なら 1 相 0.2 s なので、0.1 で
    /// 立脚の半ばに満載になる。歩容の周期より長くしないこと。
    #[serde(default = "default_gravity_feedforward_blend_s")]
    pub gravity_feedforward_blend_s: f64,
    /// ロボットモデル (`.misa`)。ポーズ・シーケンスもここから読む。
    #[serde(default = "default_model_path")]
    pub model: String,
    /// **シムと机上再生の初期姿勢。実機では使わない。**
    ///
    /// **脱力した姿勢は一意に決まらない**（どう置いたか、どこで摩擦が
    /// 止まるかで変わる）ので、実機はここを見ず毎周期の実測を始点にする。
    /// ここが要るのは、実測できる相手がいないシムと `dump` だけ。
    ///
    /// 省略時はシリアル構成なら `zero_pose_rad`、それ以外はモデルの home。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rest_pose: Option<String>,
    /// 制御ループの周期 (Hz)。バス周期以下であること。
    #[serde(default = "default_rate_hz")]
    pub rate_hz: f64,
    /// 姿勢を切り替えるときの既定の遷移時間 (s)。
    #[serde(default = "default_transition_s")]
    pub transition_s: f64,
    /// 起動直後に取る姿勢の名前（`.misa` の `[[pose]]`）。
    ///
    /// **250×350×700 mm の直方体に収める初期姿勢はここで指す。** 実際にどの
    /// 姿勢にするかは別途詰めるので、既定はモデルに入っている畳んだ姿勢
    /// `constrain` にしてある（脚を伸ばしたまま起動するより安全側）。
    #[serde(default = "default_start_pose")]
    pub start_pose: String,
    /// 電源投入後の初回起動で、**いまの姿勢をマルチターン原点に張り直す**か。
    ///
    /// # 何のためにあるのか
    ///
    /// 角度規約は `q_model = sign * q_motor + zero_pose_rad` で、**モータ角 0 が
    /// 伏せ姿勢**と決めてある。モータのマルチターンカウンタは電源投入で 0 に
    /// なるので、本来は「伏せ姿勢でモータ電源を入れる」だけで原点が揃う。
    ///
    /// ところが SBC はモータと同じ電源から作っているので、電源投入の瞬間は
    /// SBC のブート中で、操縦者がまだロボットを置いている最中かもしれない。
    /// 原点が決まる瞬間を人が狙えない。これを有効にすると、原点が決まる瞬間が
    /// **制御ループ開始の直前・脱力が確認できている時点**に移る。
    ///
    /// # 危険と、その封じ方
    ///
    /// このコマンドは**そのときの姿勢を無条件に原点にする**。立脚中に実行すれば
    /// 立脚姿勢が伏せ扱いになり、12 軸すべての `zero_pose_rad` が無効になる。
    ///
    /// したがって**電源投入後の初回起動でしか実行しない**。目印を
    /// `/dev/shm`（tmpfs。再起動で必ず消える）に置いて判定する。試合中に
    /// クラッシュしてサービスが再起動しても、そこでは張り直さない。
    /// SBC とモータが同じ電源なので「再起動で消える」＝「モータ電源が
    /// 入り直した」と一致する。**電源系統を分けたらこの前提は崩れる。**
    #[serde(default)]
    pub zero_multiturn_on_boot: bool,
    /// 脚の運動学を自動検出するときに使う「立った姿勢」の名前。
    ///
    /// この姿勢での順運動学から公称の脚の高さが決まるので、脚を伸ばし切った
    /// 姿勢を指すと歩容の立ち位置が高くなりすぎる。
    #[serde(default = "default_kinematics_pose")]
    pub kinematics_pose: String,
    /// S.BUS が途絶えたとみなすまでの時間 (ms)。
    #[serde(default = "default_teleop_timeout_ms")]
    pub teleop_timeout_ms: u64,
    /// 胴体がこれ以上傾いたら「転倒しかけている」と報告する [rad]。`0` で無効。
    ///
    /// **報告だけで、自動では脱力しない。** 荷重がかかった四足を勝手に
    /// 脱力させると崩れるので、止めるかどうかは operator が決める（受信断や
    /// 異常ビットと同じ方針）。**接地センサが無い機体では、転倒に近づいた
    /// ことを知る手がかりが IMU の姿勢角しかない。**
    ///
    /// 測るのは鉛直からの傾き（`cos θ = cos roll · cos pitch`）で、roll と
    /// pitch の和ではない。
    ///
    /// **省略時は `gait.body_attitude_max_rad + 0.3`（最低 0.5）** を使う
    /// （[`AppConfig::max_tilt_rad`]）。固定値にしないのは、**意図して傾ける
    /// 量が機体ごとに違う**から — namiashi は 0.6 rad まで傾けるので 0.5 の
    /// 固定値だと指令どおり傾けただけで転倒扱いになり、namiashi2 は 0.20 rad なので
    /// 0.9 では倒れてから気づくことになる。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_tilt_rad: Option<f64>,
}

fn default_model_path() -> String {
    "models/testquad/testquad.misa".into()
}
fn default_rate_hz() -> f64 {
    200.0
}
fn default_transition_s() -> f64 {
    1.5
}
fn default_start_pose() -> String {
    // namiashi.misa に入っている畳んだ姿勢（thigh 1.0 / calf -2.0）。
    "constrain".into()
}
fn default_kinematics_pose() -> String {
    // namiashi.misa の軽く膝を曲げた姿勢（thigh 0.3 / calf -0.6）。
    "extend".into()
}
fn default_teleop_timeout_ms() -> u64 {
    100
}


impl Default for ControlConfig {
    fn default() -> Self {
        Self {
            model: default_model_path(),
            rest_pose: None,
            rate_hz: default_rate_hz(),
            transition_s: default_transition_s(),
            start_pose: default_start_pose(),
            // 既定は false。**姿勢を無条件に原点にする**副作用があるので、
            // 明示的に書いた設定でだけ有効になるようにしてある。
            zero_multiturn_on_boot: false,
            kinematics_pose: default_kinematics_pose(),
            teleop_timeout_ms: default_teleop_timeout_ms(),
            // 省略 = 姿勢指令の上限から導く（`AppConfig::max_tilt_rad`）。
            max_tilt_rad: None,
            gravity_feedforward: GravityFeedforward::Off,
            gravity_feedforward_scale: default_gravity_feedforward_scale(),
            gravity_feedforward_blend_s: default_gravity_feedforward_blend_s(),
            keys_deadman_ms: default_keys_deadman_ms(),
            leg_joint_names: LegJointNames::default(),
        }
    }
}

fn default_gravity_feedforward_scale() -> f64 {
    1.0
}

fn default_gravity_feedforward_blend_s() -> f64 {
    0.1
}

fn default_keys_deadman_ms() -> u64 {
    1000
}

fn default_knee_flip_phase_s() -> f64 {
    0.8
}

fn default_knee_flip_out_z_m() -> f64 {
    0.0
}

fn default_knee_flip_foot_lift_m() -> f64 {
    0.02
}

fn default_knee_flip_stand_phase_s() -> f64 {
    0.5
}

fn default_knee_flip_stand_overlap() -> f64 {
    0.6
}

fn default_knee_flip_straight_margin_m() -> f64 {
    0.005
}

fn default_knee_flip_swing_min_phase_s() -> f64 {
    0.65
}

fn default_knee_flip_level_kp() -> f64 {
    1.0
}

fn default_knee_flip_level_max_m() -> f64 {
    0.02
}

fn default_knee_flip_level_rate_m_s() -> f64 {
    0.10
}

fn default_knee_flip_slide_dip_m() -> f64 {
    0.015
}

fn default_knee_flip_reverse_style() -> String {
    "slide".into()
}

fn default_knee_flip_reverse_overlap() -> f64 {
    0.2
}

fn default_knee_flip_cop_tau_s() -> f64 {
    0.0
}

fn default_knee_flip_probe_lift_m() -> f64 {
    0.03
}

fn default_knee_flip_probe_hold_s() -> f64 {
    0.4
}

fn default_knee_flip_probe_move_s() -> f64 {
    1.0
}

fn default_knee_flip_probe_rounds() -> u32 {
    0
}

fn default_knee_flip_shift_m() -> f64 {
    0.05
}

fn default_knee_flip_balance_gains() -> [f64; 4] {
    [2.8, 0.57, 7.3, 1.4]
}

fn default_knee_flip_balance_max_m() -> f64 {
    0.10
}

fn default_knee_flip_balance_rate_m_s() -> f64 {
    0.3
}

fn default_knee_flip_balance_lpf_hz() -> f64 {
    0.0
}

fn default_knee_flip_balance_sdot_lpf_hz() -> f64 {
    20.0
}

/// 膝を反転するときに荷重を外すやり方（[`GaitTuning::knee_flip_style`]）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum KneeFlipStyle {
    /// 立ったまま 1 脚ずつ（3 脚支持、胴体を対角へ寄せる）。
    #[default]
    Stand,
    /// 胴体を車輪・腹に載せて 4 脚とも浮かせ、まとめて。
    Rest,
    /// **trot の歩容と同じ対角 2 脚ずつ。** FL + RR → FR + RL。**2 脚で支える。**
    ///
    /// 点接触の足は 2 点を結ぶ直線まわりのモーメントを作れないので、静的には
    /// 釣り合わない（keel は重心が支持線から 9 mm、倒立振子の時定数 0.13 s）。
    /// そこで、浮かす前に 4 脚のまま**全身重心が支持線に乗るところまで胴体を
    /// 寄せ**（モデルから前置）、2 脚で支えている間は **IMU の傾きとエンコーダで
    /// 測った重心の位置を見て胴体を支持線と直角に動かす**
    /// （`knee_flip_balance_gains`、平均台のバランスと同じ）。それでも持つのは
    /// 数秒なので、浮かせた脚は **hip のロールで外へ倒し、腿と calf を同時に逆へ
    /// 折り返す**（浮かす → 反転 → 戻す の 3 段）。脚が一直線になる瞬間の足先の
    /// 下がり (上腿+下腿)·cos(ロール) が立ち高さを超える機体では、反転中だけ胴体を
    /// 上げる（keel は 0.30 → 0.34 m）。車輪には頼らない。
    Trot,
    /// **反転する脚を一斉に**（`knee_flip_reverse_style = "slide"` 前提）。
    ///
    /// 足を床から離さないので、何脚を同時に反転させても 4 点接地のまま。
    /// `<<` ↔ `><` は前の 2 脚、`><` ↔ `>>` は後ろの 2 脚、`<>` ↔ `><` は 4 脚とも
    /// 一斉に滑らせて折り返す。胴体を寄せる段も要らない（重心は動かさない）。
    All,
    /// **Pitch 軸（腿と calf）だけで一斉に折り返す。** hip のロールも足の滑りも使わない。
    ///
    /// 全脚をいったん伸ばし切る手前まで伸ばし（足は床に着いたまま、胴体が脚長の
    /// 手前まで上がる）、そこで膝の向きを入れ替え、元の立ち高さへ戻す。反転しない脚も
    /// 同じだけ伸び縮みするので胴体は水平のまま。伸ばし切りは特異点なので、
    /// `knee_flip_straight_margin_m` だけ手前で折り返す。3 段。
    Pitch,
}

impl KneeFlipStyle {
    pub fn label(self) -> &'static str {
        match self {
            Self::Stand => "1 脚ずつ（3 脚支持、stand）",
            Self::Rest => "4 脚まとめて（車輪・腹に載せる、rest）",
            Self::Trot => "対角 2 脚ずつ（床を滑らせる、trot）",
            Self::All => "反転する脚を一斉に（床を滑らせる、all）",
            Self::Pitch => "一斉に伸ばして折り返す（Pitch 軸だけ、pitch）",
        }
    }
    pub fn parse(s: &str) -> Option<Self> {
        match s.trim() {
            "stand" => Some(Self::Stand),
            "rest" => Some(Self::Rest),
            "trot" => Some(Self::Trot),
            "all" => Some(Self::All),
            "pitch" => Some(Self::Pitch),
            _ => None,
        }
    }
}

/// 歩容のチューニング。プロポで選ぶ 3 種（Crawl / Walk / Trot）の共通部分と、
/// 種別ごとの上書きを分けてある。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GaitTuning {
    /// 膝の曲がる向き。**機体ごとに違う。**
    ///
    /// namiashi も namiashi2 も 4 脚とも後ろ向き（thigh + / calf − で畳む）。
    ///
    /// **モデルの可動域で決まる。憶測で選ばないこと。** namiashi2 の calf は
    /// `-2.705..-0.838` で常に負なので、後脚に正の膝角を要求する `<>` は
    /// 物理的に取れない。それでも `sim` は動いてしまい、**脚が可動域に
    /// 当たって長さが変わったぶん速く前へ進んで見える**。`dump` と `sim` の
    /// 可動域検査を必ず通すこと (2026-09-01)。
    #[serde(default)]
    pub knee_pattern: KneeShape,
    /// 立ち姿勢での胴体高さ (m)。**基準姿勢の由来 a**（4 脚共通のスカラ）。
    /// `stance_pose` / `stance_feet_body` が無いときの既定。
    #[serde(default = "default_stance_height")]
    pub stance_height_m: f64,
    /// 基準姿勢の由来 b: **モデルの名前付きポーズ**。その関節角の順運動学で
    /// 脚ごとの足先位置（`nominal_foot_body`）を決める。実機で測った関節角を
    /// ポーズとして書けば、そのまま基準姿勢になる（`misa-run stance capture`）。
    /// `stance_feet_body` と同時には書けない。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stance_pose: Option<String>,
    /// 基準姿勢の由来 c: **脚ごとの足先位置**（胴体座標 [m]、FL / FR / RL / RR）。
    /// `stance capture --write` が書く形。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stance_feet_body: Option<StanceFeet>,
    /// 基準姿勢を左右で平均するか（b / c にだけ効く）。
    ///
    /// 実測はゲインと重力でつり合った姿勢なので左右で 2〜3 cm ずれる
    /// （hayaashi の実測で足先 x が FL/FR 20 mm、RL/RR 28 mm）。そのまま基準にする
    /// と左右差ごと焼き付く。**黙って対称化はしない** — 本当に非対称な機体も
    /// あるので、取ったかどうかをここに残す。
    #[serde(default)]
    pub stance_symmetrize: bool,
    /// **意図した**前後の傾き [rad]（前足が低い＝前上がりを正）。基準姿勢の
    /// 前後の高さ差から出る傾きがこれと `stance_pitch_warn_rad` 以上違えば
    /// 警告する。「うっかり傾いた」と「傾けたい」を区別できるのはここだけ。
    #[serde(default)]
    pub stance_pitch_rad: f64,
    /// 上の許容差 [rad]。既定 2°。
    #[serde(default = "default_stance_pitch_warn")]
    pub stance_pitch_warn_rad: f64,
    /// 左右差の許容 [m]（x / z）。超えたら警告。既定 1 cm。
    #[serde(default = "default_stance_symmetry_warn")]
    pub stance_symmetry_warn_m: f64,
    /// 基準姿勢の出どころ（自由記述）。`stance capture --write` が
    /// 「いつ・何から採ったか」を書く。プロファイルだけで再現できるように。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stance_note: Option<String>,
    /// 遊脚の持ち上げ高さ (m)。
    #[serde(default = "default_swing_height")]
    pub swing_height_m: f64,
    /// 前後速度の上限 (m/s)。スティック全開でこの値。
    #[serde(default = "default_max_vx")]
    pub max_vx_m_s: f64,
    /// 左右（真横）速度の上限 (m/s)。
    #[serde(default = "default_max_vy")]
    pub max_vy_m_s: f64,
    /// 旋回速度の上限 (rad/s)。
    #[serde(default = "default_max_wz")]
    pub max_wz_rad_s: f64,
    /// プロポで胴体高さを動かせる幅 (m)。`stance_height_m ± この値`。
    #[serde(default = "default_height_range")]
    pub height_range_m: f64,
    /// **屈伸の下限 [m]**（足先の点から胴体原点までの高さ。`stance_height_m` と同じ量）。
    ///
    /// **hip ヨーの脚だけで効く。** その脚では、可動域から決まる下限と
    /// これの浅いほうで止める（書かなければ従来どおり脚の長さの 30 %）。胴の下面と
    /// 床の隙間から決めること — 可動域の下限は胴が床に着くかを知らない。
    /// hip ロールの脚では読まない（`Controller::body_height_floor_m`）。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_body_height_m: Option<f64>,
    /// Crawl を `LinearCrawl`（胴体を +X 直線に載せる専用プランナ）で走らせる。
    ///
    /// **これを true にすると横移動と旋回の指令が効かなくなる**（LinearCrawl は
    /// 前進しか扱わない。実測で横・旋回とも 0）。
    ///
    /// **ただし CHAMP の crawl は静的歩容になっていない。** MuJoCo で
    /// 接地パターンを数えると（namiashi、前進 0.05、20 秒）:
    ///
    /// | | 全脚接地 | 1 本遊脚 | **2 本以上浮く** | roll 振幅 | 進む量 |
    /// |---|---|---|---|---|---|
    /// | CHAMP（既定） | 41% | 35% | **24%** | 9.9° | 64% |
    /// | LinearCrawl | 88% | 12% | **0%** | 2.4° | 101% |
    /// | 理論（接地比 0.85） | 40% | 60% | 0% | — | 100% |
    ///
    /// 全脚接地の割合は理論どおりなので**計画は正しい**。CHAMP の crawl は
    /// 重心を支持三角形へ寄せないので、1 本上げるたびに胴体が傾き、
    /// 浮くべきでない足まで離れて残りが滑る（追従誤差は 0.016 rad しかなく、
    /// **ゲインを上げると悪化する** — 24% → 68%）。
    ///
    /// つまり **crawl は「横・旋回が効くが揺れる」か「直進だけで正しい」の
    /// どちらかを選ぶことになる。** trot は roll 1.4° で問題ない。
    #[serde(default)]
    pub crawl_use_linear: bool,
    /// 歩容コントローラの種別。**既定の `auto` は `crawl_use_linear` の
    /// 従来どおりの解釈**なので、書かなければ挙動は変わらない。
    #[serde(default)]
    pub controller: GaitControllerKind,
    /// MPC の予測ホライズン（段数）。`horizon_steps * mpc_dt_per_step` が
    /// 予測窓で、Di Carlo 2018 は 300 ms 前後を使う。
    #[serde(default = "default_mpc_horizon_steps")]
    pub mpc_horizon_steps: usize,
    /// MPC の 1 段の時間 [s]。**制御周期ではない**（MPC は制御周期より
    /// 粗い刻みで先を見る）。
    #[serde(default = "default_mpc_dt_per_step")]
    pub mpc_dt_per_step: f64,
    /// MPC に**推定した胴体の高さと姿勢**を観測として渡すか。
    ///
    /// quadruped-gait の SRBD MPC は既定で「z = 公称立ち高さ、roll = pitch = 0」
    /// を現在状態に置き、参照もそこから作るので、高さと姿勢の誤差が**構造的に
    /// 見えない**（MuJoCo の trot でトルク出力が 0.06 m まで沈んでも MPC は
    /// 0.20 m に居るつもりだった）。legged_control は推定器の全状態を毎 tick
    /// MPC に渡す（`setCurrentObservation`）。これを true にすると脚
    /// オドメトリの高さと IMU の roll/pitch が MPC の現在状態に入り、参照は
    /// 公称高さ・水平のままなので誤差として効く。
    #[serde(default = "default_true")]
    pub mpc_observe_pose: bool,
    /// MPC の現在状態の**並進速度**に推定値を入れるか（既定 true）。
    ///
    /// false にすると、MPC は「胴体は指令どおりの速さで動いている」と
    /// 見なす（ランプ後の速度指令を世界向きに回して入れる）。速度の閉ループ
    /// を切る形。
    ///
    /// # なぜ切る選択肢が要るか
    ///
    /// 脚オドメトリは「接地足は世界に対して止まっている」と仮定するので、
    /// **足が進行方向へ流れていると胴体を遅く読む**。MuJoCo の trot 0.80 で
    /// 真値 0.91 m/s のところを 0.63 m/s と読んでいた（`sim` の「歩容中の
    /// 前後距離 真値 / 推定器の積分」）。MPC がその偽の不足ぶんを埋めようと
    /// 押すので、トルク出力は指令より 18 % 速く走る。位置出力では MPC の力は
    /// 位置サーボの上の前置でしかないので同じ偽の不足があっても速さは
    /// 運動学で決まる（追従率 1.02）。LKF（`estimator = "kalman"`）も足の
    /// 運動学を信じる重みなので同じ癖を持つ。
    #[serde(default = "default_true")]
    pub mpc_observe_velocity: bool,
    /// 推定器（脚オドメトリ / LKF）の立脚に**実測の接地**を使うか。
    ///
    /// 計画の立脚フラグは着地・離地の周期で実際とずれる（trot 0.80 で
    /// 各足 3〜10 % の周期）。浮いている足を「止まっている」と信じると、
    /// その足の速度がそのまま胴体速度の誤差になるので、接地を測れる Plant
    /// では実測を使う。測れない足（実機）は計画のまま。WBC の接地拘束には
    /// 影響しない（そちらは `[wbc] use_measured_contact`）。
    #[serde(default)]
    pub estimator_use_measured_contact: bool,
    /// **関節トルクから接地を推定する**（センサレス。既定 false）。
    ///
    /// 足裏センサが無い機体で `use_measured_contact` /
    /// `estimator_use_measured_contact` を効かせる道。準静的に
    /// `f = −J⁻ᵀ (τ − τ_g)` で足の垂直力を出し、`[wbc] contact_force_threshold_n`
    /// を超えた足を接地と見なす（legged_control の接地判定と同じ考え方）。
    /// **観測の接地フラグを上書きする**ので、MuJoCo でも推定のほうが使われる
    /// （`sim` は Plant の接地との一致率を終わりに出す）。実機はトルクが読める
    /// こと（namiashi は `torque_constant_nm_per_a`）が前提。
    #[serde(default)]
    pub contact_from_torque: bool,
    /// 接地力の推定で、関節の受動動力学（`[joint.dynamics]` の armature /
    /// damping / friction）をどれだけ引くかの倍率。**既定 0.5。**
    ///
    /// MuJoCo の namiashi（trot 0.80）で、位置出力・トルク出力の両方で接地の
    /// 一致率が最も高かった値（0: 位置 97 % / トルク 84 %、0.5: 97 % / 96 %、
    /// 1.0: 87 % / 95 %）。理屈では 1.0 のはずで、なぜ半分が合うかは
    /// 分かっていない（q̈ を差分で作る遅れ、MuJoCo の陰的な減衰の扱いが候補）。
    /// **実機ではモータの減衰・摩擦を同定してから決めること。**
    #[serde(default = "default_contact_passive_scale")]
    pub contact_passive_scale: f64,
    /// IMU のジャイロに掛ける一次遅れのカットオフ [Hz]。0 で無し（既定）。
    ///
    /// WBC の姿勢 kd 項・運動方程式の v、MPC の角速度観測はこの値を見る。
    /// 実機のジャイロは生値で届くので、200 Hz ホストの微分系の帰還に
    /// そのまま入れるとブリッジの遅れと組んで発振しうる。10〜20 Hz が目安
    /// （2〜3 周期の遅れ）。姿勢角には掛けない（IMU 側で融合済み）。
    #[serde(default)]
    pub imu_gyro_lpf_hz: f64,
    /// 脚オドメトリの胴体速度に掛ける一次遅れのカットオフ [Hz]。0 で無し（既定）。
    ///
    /// WBC の高さ・速度 kd 項と MPC の速度閉ループが見る値。J·q̇ を接地脚で
    /// 平均しただけの生値なので、関節速度のノイズがそのまま乗る。
    #[serde(default)]
    pub estimator_velocity_lpf_hz: f64,
    /// **膝の向きを実行中に切り替える振り付け**（`Intent.knee_pattern`）のやり方。
    ///
    /// 膝を反転するには脚を伸ばし切る（特異点を通る）ので、その脚に荷重が
    /// あってはいけない。荷重を外す方法が 2 つ:
    ///
    /// - `stand`（既定）: **立ったまま 1 脚ずつ**。他の 3 脚で支え、胴体を
    ///   反対の対角へ `knee_flip_shift_m` 寄せて重心を支持三角形に入れ、
    ///   その脚だけ浮かせて反転する。FL → RR → FR → RL の順。車輪や腹が
    ///   無い機体でも使える。1 脚あたり 6 段。
    /// - `rest`: **胴体を車輪・腹に載せて 4 脚とも浮かせ**、まとめて反転する。
    ///   `knee_flip_rest_height_m`（載ったときの胴体高さ）が要る。7 段。
    #[serde(default)]
    pub knee_flip_style: KneeFlipStyle,
    /// 全身重心の、モデルに対する実機の ずれ [m]（胴体座標 x, y）。既定 0。
    ///
    /// 膝の反転（trot）の前置と釣り合いは**モデルの重心**を見るので、実機の重心が
    /// モデルから 1 cm ずれていると、支持線に乗せたつもりの重心が外れて浮かせた
    /// 脚の側へ倒れる（4 mm で 5° 傾く系）。立って止まっているとき `run` / `sim` が
    /// 関節トルクから各足の鉛直力を出して重心を測り、5 s ごとに
    /// 「実測の重心 … → gait.com_offset_body_m = [x, y]」と出すので、それを書く。
    #[serde(default)]
    pub com_offset_body_m: [f64; 2],
    /// `rest` で、胴体が車輪・腹に載って止まる高さ [m]（地面から胴体原点）。
    /// keel は MuJoCo で 0.155〜0.16。**ここを実機の値より高く書くと足が地面を
    /// 押したまま反転に入る**（胴体が落ちて揺れる）。低く書くと足が浮かない。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub knee_flip_rest_height_m: Option<f64>,
    /// `rest` で、載ったあと足を地面から浮かす量 [m]。既定 0.02。
    #[serde(default = "default_knee_flip_foot_lift_m")]
    pub knee_flip_foot_lift_m: f64,
    /// `trot` の**重心の探り**: 浮かせる前に対角 2 脚をこれだけ [m] 浮かせて
    /// `knee_flip_probe_hold_s` 保持し、胴体が倒れ始める角加速度から実機の重心の
    /// 支持線からのずれを測る（重力がセンサ。`I·θ̈ = m·g·x`）。測ったぶん胴体を
    /// 寄せ直してから本番の浮かすに入る。浮かせる量が小さいので、倒れ始めても
    /// 足がすぐ着いて止まる（3 cm なら 5° で着く）。**kp 500 の脚は荷重で 1 cm 余り
    /// 沈んでいるので、5 mm では足が地面を離れない。** 既定 0.03。
    #[serde(default = "default_knee_flip_probe_lift_m")]
    pub knee_flip_probe_lift_m: f64,
    /// 探りで浮かせたまま測る時間 [s]。既定 0.4。
    #[serde(default = "default_knee_flip_probe_hold_s")]
    pub knee_flip_probe_hold_s: f64,
    /// 探りで足を上げ下げする時間 [s]。既定 1.0。**速く上げると脚の反動で胴体が
    /// 回り**（0.3 s で ±2°）、重力で倒れ始める角加速度が読めない。
    #[serde(default = "default_knee_flip_probe_move_s")]
    pub knee_flip_probe_move_s: f64,
    /// 反転中の胴体高さ [m]。無ければ「脚が一直線のときの足先の下がり + 3 cm」と
    /// 立ち高さの大きいほう（keel 0.337）。指定すればそのまま使う（低くもできる。
    /// 床に近づきすぎれば計画時の検査で「組めません」）。**高くすると立脚・浮かせる脚とも伸びた
    /// 状態から始まり、折り返しの動きが短くなる**（0.40 m なら calf の振りが 3.5 →
    /// 1.4 rad）うえ、一直線の瞬間の床余裕が増えて `knee_flip_reverse_overlap` を
    /// 大きくできる。上限は脚長 0.426 の手前（腿が 15° は残る 0.41）。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub knee_flip_height_m: Option<f64>,
    /// `stand` の反転中の胴体高さ [m]。**無ければ `r` / `f` で指令している今の立ち高さを
    /// そのまま保つ**（2026-09-17 のユーザー要望。脚を伸ばし切った高さ = 脚長の 94 %、
    /// keel 0.40 m は実機で不安定だった）。書けばその高さを使う（届かなければ 5 mm 刻みで
    /// 下げる）。
    ///
    /// 低い高さでは hip のロールだけでは脚が一直線になる瞬間に足先が床を掘るので、
    /// **腿を胴体から離す向きへ振って一直線を通す 5 段**（2026-09-16 に実機で通った
    /// 振り付け）へ自動で切り替わる。どちらを使ったかは反転を始めるときのログに出る。
    /// `trot` の高さは別（`knee_flip_height_m`。高くすると釣り合いの効率が落ちて倒れる）。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub knee_flip_stand_height_m: Option<f64>,
    /// `stand` の折り返しの重ね合わせ（`knee_flip_reverse_overlap` の stand 用）。
    /// **ロールで折り返す経路のときだけ効く。** 胴体 0.40 m なら床の余裕が 6 cm あるので
    /// 0.6 まで通る。既定 0.6。
    #[serde(default = "default_knee_flip_stand_overlap")]
    pub knee_flip_stand_overlap: f64,
    /// `pitch` で伸ばし切りの手前どこで折り返すか [m]（既定 0.005）。
    /// 0 だと特異点そのもので、IK が解けず膝の向きも決まらない。
    #[serde(default = "default_knee_flip_straight_margin_m")]
    pub knee_flip_straight_margin_m: f64,
    /// `stand` で**腿を振り出す経路**の 1 段の下限 [s]（0 で無し、既定 0.8）。
    /// 7 kg の腿をほぼ水平まで振る反動が胴体に出るので、速いと揺れる
    /// （MuJoCo、胴体 0.30 m: 0.5 s で 4.9°、0.65 s で 3.0°、0.8 s で 1.6°。荷重を抜く段を
    /// 分ける前は 0.5 s で 14° あった）。既定 0.65。
    #[serde(default = "default_knee_flip_swing_min_phase_s")]
    pub knee_flip_swing_min_phase_s: f64,
    /// 膝の反転中、**IMU で胴体の傾きを保つ帰還**の利き（0 で無し、既定 1.0）。
    ///
    /// 4 脚 → 3 脚に荷重が移ると、残った脚が余分に沈んで胴体が傾く（keel、MIT 500 で
    /// 2〜3°。実機はもっと大きい）。反転を始めたときの傾きを基準に、立脚の足先を
    /// `Δz = kp·(Δroll·y − Δpitch·x)` だけ上下させて戻す（1.0 が幾何そのまま）。
    /// 上限 `knee_flip_level_max_m`、変化率 `knee_flip_level_rate_m_s`。
    #[serde(default = "default_knee_flip_level_kp")]
    pub knee_flip_level_kp: f64,
    /// 水平保持で立脚の足先を上下させる量の上限 [m]。既定 0.02。
    #[serde(default = "default_knee_flip_level_max_m")]
    pub knee_flip_level_max_m: f64,
    /// 同じく変化率の上限 [m/s]。既定 0.10。
    #[serde(default = "default_knee_flip_level_rate_m_s")]
    pub knee_flip_level_rate_m_s: f64,
    /// `trot` で**浮かせる脚を床に滑らせる**。足を上げず（`knee_flip_foot_lift_m` を 0 に）、
    /// 胴体も上げず立ち高さのまま、ロールで倒して折り返す途中で足先が床を押す
    /// （一直線の瞬間で `knee_flip_slide_dip_m` まで床の下を目標にしてよい）ことを
    /// 許す。押した足が支えになるので静的に安定する見込み。浮かせる脚は
    /// `hardware.mit_gains_knee_flip_swing` で柔らかくして、床を押す力と滑りの摩擦を
    /// 小さくする。既定 false。
    #[serde(default)]
    pub knee_flip_slide: bool,
    /// `knee_flip_slide` で、浮かせる脚の足先が床の下を目標にしてよい深さ [m]。既定 0.03。
    #[serde(default = "default_knee_flip_slide_dip_m")]
    pub knee_flip_slide_dip_m: f64,
    /// `trot` の折り返しのやり方。既定 `"slide"`（下）。`"roll"` は hip のロールで脚を
    /// 外へ倒して腿と calf を同時に折り返す（脚が真下で一直線になるので胴体を 0.34 m に
    /// 上げる。釣り合いの帰還に頼り、MuJoCo で 4〜6°、重心のずれに弱い）。
    /// `"swing"` は**腿を胴体から離す向きへ振りながら calf を伸ばし**、腿が傾いた所で
    /// 一直線を通す（足先は床から離れる）ので、ロール無し・胴体は立ち高さのまま。
    /// 浮かす → 振り出す → 伸ばす → 畳む → 着ける。ロールを使わないぶん 7 kg の脚の
    /// 横の反動が無く、胴体が低いぶん釣り合いの効率もよい（MuJoCo では 19〜37° と悪い）。
    /// `"slide"`（ユーザー案、2026-09-17）は**足を床から離さず横へ滑らせる**: ロールで
    /// 外へ倒しながら脚が伸びるぶん足先が床の上を外へ動き（IK が届く所まで、keel で
    /// 約 0.2 m）、いちばん外で一直線を通して膝の向きを替え、戻す。足先は床の上の目標
    /// （頂点だけ `knee_flip_slide_dip_m` 押す）なので反転する脚も床を支え続け、
    /// **4 点で静的に安定**する。keel MuJoCo: 1 段 0.8 s で 9.5 s・傾き 1.2°、0.5 s で
    /// 5.9 s・1.8°、重心ずれ 28 mm を注入しても 1.2°、釣り合いの帰還を切っても 0.7°。
    /// 反転する脚は `hardware.mit_gains_knee_flip_swing` で柔らかく（kp 200）して床を
    /// 押す力と滑りの摩擦を小さくする（500 のままでも 1°）。
    #[serde(default = "default_knee_flip_reverse_style")]
    pub knee_flip_reverse_style: String,
    /// ロールで外へ倒しながら**腿と calf の折り返しをどこまで先に始めるか**（0〜0.9）。
    /// 浮かす段の終わりに、折り返しをこの割合まで進めておく。反転の段に残る動きが
    /// 減るので段を短くできる。**0.3 以上は途中で足先が床に近づく**（ロールが
    /// 倒れ切る前に脚が伸び始める。計画時の検査で「組めません」になる）。既定 0.2。
    /// 0 で従来どおり。
    #[serde(default = "default_knee_flip_reverse_overlap")]
    pub knee_flip_reverse_overlap: f64,
    /// `trot` の寄せる段で、**関節トルクから推定した CoP**（4 脚の鉛直力の重み付き
    /// 平均）が支持線に乗るように胴体を寄せ直す一次遅れの時定数 [s]。**既定 0 = 無し。**
    /// MuJoCo では胴体が動いている間の CoP がまったく当てにならず（残差 ±50 mm、
    /// 推定が発散）、正しい重心でも 27° 倒れた。代わりに**立って止まっている間に
    /// 測った重心のずれ**（5 s 平均のログと同じ量）を反転の前置に使う（自動）。
    #[serde(default = "default_knee_flip_cop_tau_s")]
    pub knee_flip_cop_tau_s: f64,
    /// 探りの回数（1 回目の残差を 2 回目で詰める）。**既定 0 = 探らない（試験中）。**
    ///
    /// MuJoCo（kp 500）ではまだ測れていない: 上げの反動と脚の沈みで、モデルが正しい
    /// ときも −10〜−15 mm と読み、注入した ±16〜28 mm のずれを追わない。3 cm 上げると
    /// 保持中に 17° まで倒れる回もある。使うなら sim で「重心の探り」のログが注入した
    /// ずれと合うことを確かめてから。
    #[serde(default = "default_knee_flip_probe_rounds")]
    pub knee_flip_probe_rounds: u32,
    /// `trot` の釣り合いの帰還ゲイン `[k_θ, k_ω, k_s, k_ṡ]`。胴体を支持線と直角に
    /// 動かす量 [m] = −(k_θ·θ + k_ω·θ̇ + k_s·s + k_ṡ·ṡ)。θ は支持線まわりの傾き
    /// [rad]（重心が動く向きを正）、s は**実測**（エンコーダの FK）の全身重心の
    /// 支持線からの距離 [m]。
    ///
    /// 既定は keel（m 53 kg、h 0.30 m、支持線まわりの慣性 I_cm ≈ 1.7 kg·m²、
    /// 脚の横剛性 ω_a ≈ 22 rad/s）の LQR。モデルは
    /// `I·θ̈ = m·g·(s + h·θ) − m·h·s̈`（**胴体を速く動かすとその反作用で逆へ
    /// 回る**。2 点接触の支持線まわりでは接地力がモーメントを作れないので、
    /// 角運動量は重力でしか変わらない）。設計は `scripts/knee_flip_balance_lqr.py`。
    #[serde(default = "default_knee_flip_balance_gains")]
    pub knee_flip_balance_gains: [f64; 4],
    /// 胴体を横へ動かす量の上限 [m]。既定 0.10。足の可動域と摩擦の内側。**0.05 では
    /// 上限に張り付いて倒れる向きがある**（keel `<>` → `><` で 19°、0.10 なら 4 通りの
    /// 反転がどれも 8° 以内）。
    #[serde(default = "default_knee_flip_balance_max_m")]
    pub knee_flip_balance_max_m: f64,
    /// 胴体を横へ動かす速さの上限 [m/s]。既定 0.3。**無いと帰還が上限の間で
    /// バンバンになり**、立脚の足先目標が数 ms ごとに跳んで足が滑る（MuJoCo で
    /// 片足を軸に yaw が回った）。
    #[serde(default = "default_knee_flip_balance_rate_m_s")]
    pub knee_flip_balance_rate_m_s: f64,
    /// 帰還の指令に掛ける一次遅れの遮断周波数 [Hz]。既定 0（無し）。
    ///
    /// 速度の項（θ̇・ṡ）が 1 周期ごとの揺れを拾って指令が毎周期 ±数 mm〜2 cm 跳ね、
    /// 変化率制限がそれを鋸波にして**立脚が震える**（MuJoCo、kp 500）。ところが
    /// この一次遅れを 2〜10 Hz のどれにしても、ṡ の一次遅れを 10 Hz にしても、
    /// 倒れる向きが出る（位相余裕がほとんど無い）。**震えを止めると立たない**のが
    /// いまの釣り合いの実力で、実機に持ち込める状態ではない。
    #[serde(default = "default_knee_flip_balance_lpf_hz")]
    pub knee_flip_balance_lpf_hz: f64,
    /// 実測の重心速度 ṡ の一次遅れ [Hz]。既定 20。
    #[serde(default = "default_knee_flip_balance_sdot_lpf_hz")]
    pub knee_flip_balance_sdot_lpf_hz: f64,
    /// `stand` で、反転する脚の対角へ胴体を寄せる量 [m]。既定 0.05
    /// （keel の足パターン ±0.245 × ±0.197 で、重心が対角線から約 5 cm 内側に入る）。
    #[serde(default = "default_knee_flip_shift_m")]
    pub knee_flip_shift_m: f64,
    /// 振り付けの 1 段の時間 [s]（`rest` / `trot`）。胴体を下ろす・上げる・寄せる段は
    /// この 2 倍。既定 0.8。
    #[serde(default = "default_knee_flip_phase_s")]
    pub knee_flip_phase_s: f64,
    /// `stand` の 1 段の時間 [s]。3 脚支持は静的に安定（倒れない）が、7 kg の脚を
    /// 振る反動と立脚の沈みで胴体は揺れる。keel MuJoCo、反転中だけ hip / thigh を
    /// kp 2000 / kd 20（`hardware.mit_gains_knee_flip`）、胴体 0.40 m・重ね合わせ 0.6
    /// （`knee_flip_stand_height_m` / `knee_flip_stand_overlap`）で、反転中の傾きの
    /// 最大は 0.65 s で 2.0°、0.5 s で 3.1°、0.4 s で 3.4°（それぞれ 15 / 11.5 / 9.2 s）。
    /// 胴体 0.34 m のままだと 0.5 s で 8°、MIT 500 / 5 のままなら 16°。既定 0.5。
    #[serde(default = "default_knee_flip_stand_phase_s")]
    pub knee_flip_stand_phase_s: f64,
    /// **`pitch` の 1 段の時間【秒】。** `0` なら [`Self::knee_flip_phase_s`]。
    ///
    /// **反転ぜんたいはこの 5 倍**（伸ばす 2 + 折り返す 1 + 戻す 2 段ぶん）。
    /// `1.0` なら 5.0 s。`check` と起動ログは両方を出す。
    ///
    /// # なぜ別に持つのか
    ///
    /// `knee_flip_phase_s` は `trot` の振り付けに合わせて決めた値で、
    /// `pitch` には短すぎることがある。**pitch は伸ばし切りの手前まで
    /// 胴体を持ち上げる**ので、頂点付近では `dz/dθ` が小さくなり、同じ
    /// 上昇速度でも膝の要求角速度が跳ね上がる。
    ///
    /// hayaashi（脚長 0.426、立ち 0.300、余裕 5 mm、1 段 0.5 s）の計算:
    /// 伸ばす段の山の速度 0.227 m/s に対し `dz/dθ` が 0.033 m/rad しか
    /// なく、**膝に 7.0 rad/s**（安全ゲート 8.0、定格 10.47）を要求する。
    /// 実機はここでふらつく。1 段を 0.8 s にすると 4.4 rad/s、
    /// [`Self::knee_flip_straight_margin_m`] を 0.015 と併せて 2.3 rad/s。
    #[serde(default)]
    pub knee_flip_pitch_phase_s: f64,
    /// 膝を伸ばし切るときに脚を向ける方向。**胴体座標で足先が hip より
    /// これだけ下**になる角度に腿を振る（前脚は前へ、後脚は後ろへ）。
    /// 0 なら水平（既定）。下げると、畳んだ calf を伸ばす途中で下腿が真下を
    /// 向く瞬間の足先が出発した面より下がる（keel は 0.08 で 9 mm 下がって
    /// 振り付けが組めない）。伸ばした脚は前脚なら前、後脚なら後ろへ
    /// 腿 + 下腿ぶん突き出る。
    #[serde(default = "default_knee_flip_out_z_m")]
    pub knee_flip_out_z_m: f64,
    /// MPC の接地力のコスト（`SrbdMpcConfig::r_diag`）。`None`（既定）なら
    /// 質量から決める: namiashi（2.4 kg）で詰めた 1e-3 を `(2.4 g / m g)²` で
    /// 伸ばし、力を体重で割った無次元量に対して同じ罰にする。重い機体で
    /// 既定の 1e-3 のままだと、体重を支えない解が最適になる（hayaashi）。
    #[serde(default)]
    pub mpc_force_cost: Option<f64>,
    /// 胴体の状態（高さ・速度）をどう推定するか。
    ///
    /// - `leg_odometry`（既定）: 接地足の運動学だけ。状態を持たず毎周期の
    ///   観測で決まる。IMU は姿勢と角速度しか使わない。
    /// - `kalman`: legged_control の 18 状態 LKF
    ///   （`legged_estimation::LinearKalmanEstimator`）。IMU の加速度で予測し、
    ///   足の運動学で補正する。接地していない足は共分散を 100 倍にして
    ///   ほとんど見ない。**加速度計が要る** — MuJoCo は胴体速度の差分で
    ///   作る。計画に対する位置誤差は変わらず脚オドメトリで出す。
    #[serde(default)]
    pub estimator: EstimatorKind,
    /// 接地点の捕捉点フィードバックのゲイン [s]。**既定 0（無効）。**
    ///
    /// quadruped-gait の既定は 0.05 だが、**追従の悪い相手には正帰還になる**
    /// （観測速度と指令の差で着地点を動かすので、追従誤差を増幅する）。
    /// namiashi では MPC 単体で trot が +0.496 → +0.154 m に落ち、hayaashi では
    /// MPC + WBC が −0.15 m・ヨー 63° で歩けなかった（0 にしたら +1.16 m、
    /// 96 %）。articara も 0 に落としている。効かせるなら機体で値を出す。
    #[serde(default = "default_mpc_capture_point_gain_s")]
    pub mpc_capture_point_gain_s: f64,
    /// 捕捉点フィードバックの**パルス項**の傾き。**既定 0（無効）。**
    ///
    /// `feedback = k_linear·v_err + sign(v_err)·k_pulse·max(|v_err| − v_db, 0)`
    ///
    /// **線形項（`mpc_capture_point_gain_s`）と性質が違う。** あちらは毎周期の
    /// 速度誤差に効くので、追従の悪い相手では誤差を着地点へ増幅する正帰還に
    /// なる（keel で歩けなくなり 0 にした）。こちらは**不感帯を超えるまで
    /// 厳密に 0** なので、定常歩行では一切効かず、押されたときだけ着地点が動く。
    ///
    /// quadruped-gait の実験では `k_pulse ≳ 0.20` / `v_db ≈ 0.05 m/s` で、
    /// ドリフトを増やさずに横方向へ 5 cm 以上の着地点を取れた。
    #[serde(default)]
    pub mpc_capture_point_pulse: f64,
    /// パルス項の不感帯 [m/s]。**これ未満の速度誤差では着地点を動かさない。**
    #[serde(default)]
    pub mpc_capture_point_deadband_m_s: f64,
    /// **外乱から立ち直る間だけ安全ゲートの上限を緩める** [rad/s]。`0` で無効。
    ///
    /// 目標レートの上限（`hardware.max_target_rate_rad_s`、keel は 8.0）は
    /// 「目標が跳んだ」異常を捕まえるためのもので、**押されて踏み出すときの
    /// 正当に速い目標と区別できない**。keel の実測で、横 500 N を受けた
    /// 復帰の踏み出しは 33.7 rad/s を要求する（通常の歩行は 5.8）。
    ///
    /// 引き金は捕捉点パルスと同じ「速度誤差が
    /// [`Self::mpc_capture_point_deadband_m_s`] を超えた」。窓は
    /// `misa_core::MAX_RECOVERY` で強制的に閉じ、**開いていられるのは時間の
    /// 1/3 まで**なので、引き金が張り付いてもゲートは無効にならない。
    #[serde(default)]
    pub recovery_target_rate_rad_s: f64,
    /// 同じ窓のあいだのトルク上限。**モデルの定格に対する倍率**（`0` で無効）。
    ///
    /// 立ち上げ用の上限は定格の 4 割ほどなので復帰の踏み出しが当たる
    /// （keel の実測で延べ 813 軸）。`1.0` でモデルの定格まで許す。
    #[serde(default)]
    pub recovery_torque_scale: f64,
    /// **位置保持のゲイン** [1/s]。`Intent::hold_position` が立っている間、
    /// 位置誤差にこれを掛けたものが速度指令になる。`0` で無効。
    ///
    /// `v = clamp(kp · (目標 − いまの推定位置), 速度の上限)`。0.5 なら
    /// 「0.4 m ずれていたら 0.2 m/s で戻る」。上限は `max_vx_m_s` などが効く。
    ///
    /// **位置の基準は脚オドメトリの積算しかない。** 滑りで誤差が溜まるので
    /// 分単位の錨には使えない。押されて流されたぶんを数十秒で戻す用途向け。
    #[serde(default)]
    pub hold_position_kp: f64,
    /// **向きも保持する**ときの比例ゲイン [1/s]。`0` で無効（既定）。
    ///
    /// `wz = clamp(kp · wrap(目標ヨー − 実測ヨー), max_wz_rad_s)`。位置と
    /// 違って**実測ヨー（IMU）を使う**。歩容が持っているヨーは指令を積んだ
    /// 計画値なので、それと比べても誤差は出ない。
    ///
    /// **押された後に戻らないのは向きだけ。** roll と pitch は WBC の姿勢
    /// タスクが常時 0 へ引くので自然に戻るが、ヨーは歩容の進行方向そのもので
    /// WBC の対象外。keel の 500 N 横 push では、復帰の踏み出しが左右非対称に
    /// 効いて 17° 残る（外力のモーメントではなく、戻る動作の副産物）。
    ///
    /// **ヨーの基準は IMU の積分しかない。** 位置と同じで分単位の錨には
    /// ならない。地磁気や外部基準が無い実機では徐々に流れる。
    #[serde(default)]
    pub hold_yaw_kp: f64,
    /// **保持のしかた**（[`HoldMode`]）。既定 `position`（従来どおり、その場に留まる）。
    ///
    /// `line` にすると、保持を始めた時点の位置と向きを通る**直線の上を前後に歩く**。
    /// 前後の速さは操縦の指令のまま、横の速さと旋回は直線からの横ずれと向きのずれから
    /// 作る（操縦の横・旋回は使わない）。ゲインは [`Self::hold_position_kp`]（横）と
    /// [`Self::hold_yaw_kp`]（向き）、上限は `max_vy_m_s` / `max_wz_rad_s`。
    #[serde(default)]
    pub hold_mode: HoldMode,
    /// **外乱を受けたら立ち幅を広げる量** [m]（片側）。`0` で無効。
    ///
    /// 500 N 級の転倒は「足が食いついて、その足を支点に倒れる」= 躓きで
    /// 起きる。効くのは接地幅で、keel の実測（横 push、trot 0.12）:
    ///
    ///   幅 ±0.12   400 N で転倒、歩行 +2.254 m、ΣI² 461
    ///   幅 ±0.1955 500 N まで、  歩行 +1.968 m、ΣI² 554  ← 既定
    ///   幅 ±0.25   600 N で 9.4°、歩行 +1.505 m、ΣI² 866
    ///   幅 ±0.30   600 N で 5.5°、歩行 +1.173 m、ΣI² 1154
    ///
    /// **広いほど転ばないが、歩けなくなり電流も増える**（±0.30 で速度 −40%、
    /// 電流 2 倍）。常時広げるのは割に合わないので、**押されたときだけ
    /// 広げる。** 引き金は捕捉点パルスと同じ速度誤差の不感帯。
    #[serde(default)]
    pub recovery_stance_widen_m: f64,
    /// 立ち幅を広げる／戻すときの一次遅れ [s]。既定 0.2。
    ///
    /// **階段状に動かさない。** 立ち姿勢の基準が跳ぶと接地している足まで
    /// 横へ動かそうとする。
    #[serde(default = "default_widen_tau")]
    pub recovery_stance_widen_tau_s: f64,
    /// 速度指令を 0 から最大まで振り切るのにかける時間 [s]。0 でランプ無し。
    ///
    /// **歩容はスティックが動いた瞬間に出力を階段状に飛ばす。** 実測で
    /// 制御 1 周期あたり Crawl 31.5 / Walk 23.0 / Trot 9.9 rad/s
    /// （Crawl は 5 ms で 9.0°）。2 tick 目以降は滑らかなので跳ぶのは
    /// 切り替わりの 1 点だけで、スティック側を鈍らせれば消える
    /// （0.5 s のランプで Crawl 31.5 → 3.34 rad/s）。
    #[serde(default = "default_velocity_ramp_s")]
    pub velocity_ramp_s: f64,
    /// 速度指令を**落とす**ときのランプ時間 [s]。0 でランプ無し。
    ///
    /// **上げる側 (`velocity_ramp_s`) と別にしてある。止まるのは速い方が
    /// よい。** スティックを中立に戻してから実際に止まるまでが長いと、
    /// リング外へ出る。上げる側は滑らかさのために鈍らせてよいが、
    /// 下げる側を同じ時間にする理由は無い。
    #[serde(default = "default_velocity_ramp_stop_s")]
    pub velocity_ramp_stop_s: f64,
    /// 速度をちょうど 0 にする前に、全脚接地を待つ上限 [s]。0 で待たない。
    ///
    /// 歩容は `v = 0` で静止姿勢へ分岐し、遊脚を一気に接地させる
    /// （実測 35.4 rad/s = 制御 1 周期で 10.2°）。全脚が接地した瞬間に
    /// 0 へ落とせば跳ばない。
    ///
    /// **ただし trot では 4 脚が同時に接地しないことがあり、その場合は
    /// 毎回この時間だけ待ち切る。** 長くすると「スティックを戻しても
    /// 止まらない」になるので、**遊脚 1 回ぶんで足りる長さにする**。
    /// かつて 2.0 s 固定だったため、停止に最大 2.5 s かかっていた。
    #[serde(default = "default_stop_settle_s")]
    pub stop_settle_s: f64,
    /// 胴体姿勢をプロポで傾けられる上限 (rad)。**0 で機能ごと無効**。
    ///
    /// CH8 が ON のとき、CH1 がロール、CH3 がピッチになる（OFF のときは
    /// CH1 = 横移動、CH3 = 高さのまま）。歩容が出した足先位置を回してから
    /// IK を解き直すので、**足は接地したまま胴体だけ傾く**。
    ///
    /// **傾けると脚の可動域を食う。** `start` ポーズの calf は可動域まで
    /// 10°、`constrain_2` は 5.55° しかない。大きくすると IK が届かない脚が
    /// 出る（クランプされて姿勢が崩れる）。`dump` で範囲内に収まる角度を
    /// 確かめてから上げること。
    #[serde(default)]
    pub body_attitude_max_rad: f64,
    /// 胴体姿勢の追従時定数 (s)。CH8 を切り替えた瞬間に胴体が跳ねないよう
    /// 一次遅れを入れる。0 で素通し。
    #[serde(default = "default_body_attitude_tau_s")]
    pub body_attitude_tau_s: f64,
    /// **胴体高さを動かす速さの上限** [m/s]。`0` で素通し（既定。従来どおり）。
    ///
    /// # なぜ要るのか
    ///
    /// 高さの指令は歩容の立ち位置そのもの（`nominal_foot_body.z`）を動かす
    /// ので、段差で入れると**その 1 周期で脚を伸縮しろ**という目標になる。
    /// hayaashi で 0.05 m を一度に入れると膝の目標が **89 rad/s**（定格
    /// 10.47、安全ゲート 8.0）、機械出力が 2232 W 跳ねた。ゲートが丸めるので
    /// 落ちはしないが、実機でやる動きではない。
    ///
    /// 屈伸のように意図して高さを振るなら、ここを入れて一定速度で動かす。
    /// 0.05 m/s なら 0.05 m の上下に 1 秒。
    #[serde(default)]
    pub body_height_rate_m_s: f64,
    /// 歩容種別ごとの周期 (s)。指定が無ければ `quadruped-gait` のプリセット値。
    #[serde(default)]
    pub crawl_cycle_s: Option<f64>,
    #[serde(default)]
    pub walk_cycle_s: Option<f64>,
    #[serde(default)]
    pub trot_cycle_s: Option<f64>,
    /// 歩容種別ごとの接地比 [0.30, 0.95]。指定が無ければ `quadruped-gait` のプリセット値
    /// （crawl 0.85 / walk 0.75 / trot 0.5）。
    ///
    /// **遊脚の時間は 周期 × (1 − 接地比)。** 接地比の高い歩容は、周期を伸ばしても遊脚は
    /// 短いまま（0.85 なら周期の 15 %）なので、1 本ずつゆっくり置きたいときは接地比も下げる。
    /// crawl は 0.75 より下げると 3 脚支持の時間が無くなる（1 本ずつ出す歩容でなくなる）。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub crawl_duty: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub walk_duty: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub trot_duty: Option<f64>,
    /// 実行中に上書きする周期（操縦の `t` / `g`、シムの `--cycle`）の上限 [s]。
    ///
    /// 省略時は 2 s と、上の 3 つの周期のうち長いほう。**基準の周期を 2 s より長く
    /// したプロファイルで、操縦で周期を触った瞬間に 2 s へ丸められないため。**
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_cycle_s: Option<f64>,
    /// **crawl の重心移動**: 脚を上げる前に胴体を残り 3 脚の支えの三角形の内側へ寄せる量。
    /// 三角形の重心までの割合 [0, 1]。**0（既定）で無効**（従来どおり）。
    ///
    /// 全方向の crawl（CHAMP / MPC）で効く（LinearCrawl は自分の横揺れを持つ）。遊脚が長い
    /// ほど、3 脚で支えるあいだに胴体が支えの縁まわりへ倒れやすいので効く。
    #[serde(default)]
    pub crawl_com_shift: f64,
    /// 重心移動を寄せ始める・戻す時間 [s]。離地のこの時間前から寄せ、着地からこの時間で戻す。
    /// 省略時は遊脚の時間（周期 × (1 − 接地比)）。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub crawl_com_shift_ramp_s: Option<f64>,
    /// 重心移動の速さの上限 [m/s]。
    #[serde(default = "default_crawl_com_shift_rate")]
    pub crawl_com_shift_rate_m_s: f64,
    /// 重心移動の前後（x）・左右（y）それぞれの倍率 `[x, y]`。**既定 `[1, 1]`**（従来どおり）。
    /// `[0, 1]` で左右にだけ寄せる: 胴体の前後は指令の速さのまま進み、行ったり戻ったりしない
    /// （その分、`crawl_com_shift` を大きくして左右の寄せで余裕を作る）。
    #[serde(default = "default_crawl_com_shift_axes")]
    pub crawl_com_shift_axes: [f64; 2],
    /// 1 歩の最大歩幅 [m]。指定が無ければ `quadruped-gait` のプリセット値
    /// （crawl 0.06 / walk 0.08 / trot 0.10）。
    ///
    /// # ここが速度の上限を決める
    ///
    /// 歩容が出せる速度は `歩幅 / (周期 × 接地比)` で頭打ちになる。
    /// プリセットのままだと、この機体（脚長 0.306 m）では
    ///
    /// | | 歩幅 | 周期 | 接地比 | 上限 |
    /// |---|---|---|---|---|
    /// | crawl | 0.06 | 1.667 | 0.85 | **0.042 m/s** |
    /// | walk | 0.08 | 0.600 | 0.75 | 0.178 m/s |
    /// | trot | 0.10 | 0.400 | 0.50 | 0.500 m/s |
    ///
    /// **crawl は 0.042 m/s しか出ない。** プロファイルの `max_vx_m_s`
    /// (0.15) を指令しても届かず、追従率だけが落ちる。それはコントローラの
    /// 失敗ではなく算術で、**歩幅を上げないと直らない**（articara が
    /// namiashi の WBC を詰めたとき、いちばん効いたのがこれ）。
    ///
    /// articara の詰めた値は 3 歩容とも **0.145 m**（脚長の 47 %）。
    /// **上げると遊脚の擦りが出る**ので `swing_height_m` も一緒に上げること
    /// （crawl は 0.005 → 0.040 で追従率 74 % → 104 %）。
    #[serde(default)]
    pub step_length_m: Option<f64>,
}

fn default_stance_pitch_warn() -> f64 {
    0.035
}
fn default_stance_symmetry_warn() -> f64 {
    0.01
}
fn default_stance_height() -> f64 {
    // 脚は thigh 0.1528 + calf 0.1528 = 0.306 m。膝を曲げた常用姿勢としての初期値。
    0.20
}
fn default_swing_height() -> f64 {
    0.03
}
fn default_max_vx() -> f64 {
    0.15
}
fn default_max_vy() -> f64 {
    0.08
}
fn default_max_wz() -> f64 {
    0.6
}
/// quadruped-gait の `SrbdMpcConfig::default()` と同じ。
fn default_contact_passive_scale() -> f64 {
    0.5
}
fn default_true() -> bool {
    true
}

fn default_mpc_horizon_steps() -> usize {
    10
}

fn default_mpc_dt_per_step() -> f64 {
    0.030
}

/// `quadruped_gait::mpc_controller::DEFAULT_CAPTURE_POINT_GAIN_S`。
fn default_widen_tau() -> f64 {
    0.2
}

fn default_mpc_capture_point_gain_s() -> f64 {
    0.0
}

fn default_velocity_ramp_s() -> f64 {
    0.5
}

fn default_velocity_ramp_stop_s() -> f64 {
    0.15
}

fn default_stop_settle_s() -> f64 {
    0.25
}

fn default_body_attitude_tau_s() -> f64 {
    0.15
}

fn default_crawl_com_shift_rate() -> f64 {
    0.1
}

fn default_crawl_com_shift_axes() -> [f64; 2] {
    [1.0, 1.0]
}

fn default_height_range() -> f64 {
    0.04
}

impl Default for GaitTuning {
    fn default() -> Self {
        Self {
            knee_pattern: KneeShape::default(),
            stance_height_m: default_stance_height(),
            stance_pose: None,
            stance_feet_body: None,
            stance_symmetrize: false,
            stance_pitch_rad: 0.0,
            stance_pitch_warn_rad: default_stance_pitch_warn(),
            stance_symmetry_warn_m: default_stance_symmetry_warn(),
            stance_note: None,
            swing_height_m: default_swing_height(),
            max_vx_m_s: default_max_vx(),
            max_vy_m_s: default_max_vy(),
            max_wz_rad_s: default_max_wz(),
            height_range_m: default_height_range(),
            min_body_height_m: None,
            crawl_use_linear: false,
            controller: GaitControllerKind::default(),
            mpc_horizon_steps: default_mpc_horizon_steps(),
            mpc_dt_per_step: default_mpc_dt_per_step(),
            mpc_capture_point_gain_s: default_mpc_capture_point_gain_s(),
            mpc_capture_point_pulse: 0.0,
            mpc_capture_point_deadband_m_s: 0.0,
            recovery_target_rate_rad_s: 0.0,
            recovery_torque_scale: 0.0,
            hold_position_kp: 0.0,
            hold_yaw_kp: 0.0,
            hold_mode: HoldMode::Position,
            recovery_stance_widen_m: 0.0,
            recovery_stance_widen_tau_s: default_widen_tau(),
            mpc_observe_pose: true,
            mpc_observe_velocity: true,
            estimator_use_measured_contact: false,
            contact_from_torque: false,
            contact_passive_scale: default_contact_passive_scale(),
            imu_gyro_lpf_hz: 0.0,
            estimator_velocity_lpf_hz: 0.0,
            knee_flip_style: KneeFlipStyle::default(),
            com_offset_body_m: [0.0, 0.0],
            knee_flip_rest_height_m: None,
            knee_flip_foot_lift_m: default_knee_flip_foot_lift_m(),
            knee_flip_stand_height_m: None,
            knee_flip_stand_overlap: default_knee_flip_stand_overlap(),
            knee_flip_height_m: None,
            knee_flip_straight_margin_m: default_knee_flip_straight_margin_m(),
            knee_flip_swing_min_phase_s: default_knee_flip_swing_min_phase_s(),
            knee_flip_level_kp: default_knee_flip_level_kp(),
            knee_flip_level_max_m: default_knee_flip_level_max_m(),
            knee_flip_level_rate_m_s: default_knee_flip_level_rate_m_s(),
            knee_flip_slide: false,
            knee_flip_slide_dip_m: default_knee_flip_slide_dip_m(),
            knee_flip_reverse_style: default_knee_flip_reverse_style(),
            knee_flip_reverse_overlap: default_knee_flip_reverse_overlap(),
            knee_flip_cop_tau_s: default_knee_flip_cop_tau_s(),
            knee_flip_probe_lift_m: default_knee_flip_probe_lift_m(),
            knee_flip_probe_hold_s: default_knee_flip_probe_hold_s(),
            knee_flip_probe_move_s: default_knee_flip_probe_move_s(),
            knee_flip_probe_rounds: default_knee_flip_probe_rounds(),
            knee_flip_shift_m: default_knee_flip_shift_m(),
            knee_flip_balance_gains: default_knee_flip_balance_gains(),
            knee_flip_balance_rate_m_s: default_knee_flip_balance_rate_m_s(),
            knee_flip_balance_lpf_hz: default_knee_flip_balance_lpf_hz(),
            knee_flip_balance_sdot_lpf_hz: default_knee_flip_balance_sdot_lpf_hz(),
            knee_flip_balance_max_m: default_knee_flip_balance_max_m(),
            knee_flip_phase_s: default_knee_flip_phase_s(),
            knee_flip_stand_phase_s: default_knee_flip_stand_phase_s(),
            knee_flip_pitch_phase_s: 0.0,
            knee_flip_out_z_m: default_knee_flip_out_z_m(),
            mpc_force_cost: None,
            estimator: EstimatorKind::LegOdometry,
            velocity_ramp_s: default_velocity_ramp_s(),
            velocity_ramp_stop_s: default_velocity_ramp_stop_s(),
            stop_settle_s: default_stop_settle_s(),
            // **既定は無効。** 制御ループの出力に手が入る機能なので、
            // 設定で明示的に上げるまで従来と 1 ビットも変わらない出力を出す。
            body_attitude_max_rad: 0.0,
            body_attitude_tau_s: default_body_attitude_tau_s(),
            body_height_rate_m_s: 0.0,
            crawl_cycle_s: None,
            walk_cycle_s: None,
            trot_cycle_s: None,
            crawl_duty: None,
            walk_duty: None,
            trot_duty: None,
            max_cycle_s: None,
            crawl_com_shift: 0.0,
            crawl_com_shift_ramp_s: None,
            crawl_com_shift_rate_m_s: default_crawl_com_shift_rate(),
            crawl_com_shift_axes: default_crawl_com_shift_axes(),
            step_length_m: None,
        }
    }
}

/// ポーズ再生の設定。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PoseConfig {
    /// プロポのポーズ再生スイッチで走らせるもの。`.misa` の
    /// `[[sequence]]` 名、または `[[pose]]` 名。
    #[serde(default = "default_greeting")]
    pub greeting: String,
    /// **CH8 を押しながら CH7** で再生するもの。空なら [`Self::greeting`]。
    ///
    /// 振る足を現場で選べるようにするためのもの。空きチャンネルが無いので、
    /// 既にある CH8（姿勢モード）を修飾キーとして使う。
    #[serde(default = "default_greeting_alt")]
    pub greeting_alt: String,
    /// チキンヘッドの基準角 (rad)。胴体ピッチ 0 のときの腕角。
    #[serde(default)]
    pub chicken_head_base_rad: f64,
    /// チキンヘッドの補償ゲイン。1.0 で胴体ピッチを完全に打ち消す。
    #[serde(default = "default_chicken_gain")]
    pub chicken_head_gain: f64,
    /// チキンヘッドの一次遅れ時定数 (s)。IMU のノイズをサーボへ通さないため。
    #[serde(default = "default_chicken_tau")]
    pub chicken_head_tau_s: f64,
}

fn default_greeting() -> String {
    "greeting".into()
}

fn default_greeting_alt() -> String {
    String::new()
}
fn default_chicken_gain() -> f64 {
    1.0
}
fn default_chicken_tau() -> f64 {
    0.05
}

impl Default for PoseConfig {
    fn default() -> Self {
        Self {
            greeting: default_greeting(),
            greeting_alt: default_greeting_alt(),
            chicken_head_base_rad: 0.0,
            chicken_head_gain: default_chicken_gain(),
            chicken_head_tau_s: default_chicken_tau(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 関節名は省略すれば従来の表そのもの（既存のプロファイルは何も変わらない）。
    #[test]
    fn leg_joint_names_default_to_the_built_in_table() {
        let r = LegJointNames::default().resolve();
        for l in 0..4 {
            for k in 0..3 {
                assert_eq!(r[l][k], misa_hal::joint::JOINT_NAMES[l][k]);
            }
        }
        // 書き出しにも出ない（`config` の出力が変わらない）。
        assert!(!toml::to_string(&AppConfig::default()).unwrap().contains("leg_joint_names"));
    }

    /// hip ヨーの脚の URDF の名前を型で書ける。`{leg}` の無い型は弾く。
    #[test]
    fn leg_joint_names_come_from_a_template_per_kind() {
        let cfg = AppConfig::from_toml(
            "name = \"yawleg\"\n[control.leg_joint_names]\nhip = \"{leg}_hip_yaw_joint\"\n\
             thigh = \"{leg}_thigh_pitch_joint\"\ncalf = \"{leg}_calf_pitch_joint\"\n\
             [hardware]\nkind = \"ros2\"\nnode_name = \"n\"\nnamespace = \"/yawleg\"\n\
             command_topic = \"/c\"\nstate_topic = \"/s\"\n",
        )
        .unwrap();
        let r = cfg.control.leg_joint_names.resolve();
        assert_eq!(r[0], ["FL_hip_yaw_joint", "FL_thigh_pitch_joint", "FL_calf_pitch_joint"]);
        assert_eq!(r[3][2], "RR_calf_pitch_joint");
        let mut bad = cfg.clone();
        bad.control.leg_joint_names.calf = "calf_joint".into();
        assert!(bad.validate().unwrap_err().contains("{leg}"));
    }

    /// 接地の傾斜は**歩容ごとに持てる**。書いていない歩容は共通値に落ちる。
    ///
    /// trot は傾斜を入れると棄却が 2.5 % → 0.1 %、crawl は入れると到達距離が
    /// 3 割落ちる。逆向きなので 1 つの値では決められない。
    #[test]
    fn the_contact_ramp_falls_back_to_the_shared_value_per_gait() {
        use misa_core::GaitSelect;
        let cfg = WbcConfig {
            contact_ramp_s: 0.02,
            crawl_contact_ramp_s: Some(0.0),
            ..WbcConfig::default()
        };
        assert_eq!(cfg.contact_ramp_for(GaitSelect::Crawl), 0.0, "書いた歩容はその値");
        assert_eq!(cfg.contact_ramp_for(GaitSelect::Walk), 0.02, "書いていなければ共通値");
        assert_eq!(cfg.contact_ramp_for(GaitSelect::Trot), 0.02);

        // 歩容ごとの指定が無ければ、3 歩容とも共通値のまま（既存の挙動）。
        let flat = WbcConfig { contact_ramp_s: 0.02, ..WbcConfig::default() };
        for g in [GaitSelect::Crawl, GaitSelect::Walk, GaitSelect::Trot] {
            assert_eq!(flat.contact_ramp_for(g), 0.02);
        }
    }

    /// **軸種別の上限は脚 12 軸にだけ効く。** モデルの定格の比（keel は
    /// calf 180 / hip・thigh 96）を一律の 1 つに潰さないための口。
    #[test]
    fn a_per_joint_ceiling_beats_the_flat_one_on_leg_axes() {
        let cfg = WbcConfig {
            torque_scale: 1.0,
            max_torque_nm: 40.0,
            max_torque_nm_by_joint: Some([40.0, 40.0, 75.0]),
            ..WbcConfig::default()
        };
        assert_eq!(cfg.torque_ceiling_for(96.0, "FL_hip_joint"), 40.0);
        assert_eq!(cfg.torque_ceiling_for(96.0, "RR_thigh_joint"), 40.0);
        assert_eq!(cfg.torque_ceiling_for(180.0, "RL_calf_joint"), 75.0);
        // 脚でない軸は一律のほうを使う。
        assert_eq!(cfg.torque_ceiling_for(96.0, "arm_pitch_joint"), 40.0);
        // **モデルの上には行かない。**
        assert_eq!(cfg.torque_ceiling_for(30.0, "RL_calf_joint"), 30.0);
    }

    /// 指定が無ければ従来どおり。
    #[test]
    fn without_a_per_joint_ceiling_nothing_changes() {
        let cfg = WbcConfig {
            torque_scale: 1.0,
            max_torque_nm: 40.0,
            ..WbcConfig::default()
        };
        assert_eq!(cfg.torque_ceiling_for(180.0, "RL_calf_joint"), 40.0);
        assert_eq!(cfg.torque_ceiling(180.0), 40.0);
    }

    /// **モデルファイルを `--config` に渡せてしまってはいけない。**
    ///
    /// 全フィールドに serde の既定値があるので、放っておくと TOML なら
    /// 何でも通る。実際 `.misa` が「設定: OK」と出て、ゼロ点 0 / 符号 +1 の
    /// **未校正の既定値**で実機を動かせる状態だった (2026-08-22)。
    #[test]
    fn a_model_file_is_not_accepted_as_a_config() {
        let misa = r#"
[[pose]]
name = "start"

[pose.angles]
FL_hip_joint = 0.0
"#;
        let e = AppConfig::from_toml(misa).unwrap_err();
        assert!(e.contains("[hardware]"), "{e}");
        assert!(e.contains("モデルファイル"), "{e}");
    }

    #[test]
    fn an_empty_toml_is_not_accepted_as_a_config() {
        // ファイルを指定した以上、中身が設定であることを求める。
        // 既定値で走らせたいなら --config を付けない。
        assert!(AppConfig::from_toml("").is_err());
    }

    /// **名前は実行時のパスに入る。**
    ///
    /// 脚バスの flock (`/run/lock/misa-legs-<name>.lock`) と、マルチターン
    /// 原点の目印 (`/dev/shm/misa-multiturn-zeroed-<name>`) に埋め込まれる。
    /// `/` や `..` を通すと、プロファイル 1 枚で別のディレクトリのファイルを
    /// 掴みに行けてしまう。
    #[test]
    fn a_robot_name_that_would_escape_its_path_is_rejected() {
        for bad in ["../../etc/passwd", "a/b", "", "name with space", "名前"] {
            let mut cfg = AppConfig::default();
            cfg.name = bad.to_string();
            assert!(
                cfg.validate().is_err(),
                "name {bad:?} が通ってしまった"
            );
        }
    }

    #[test]
    fn the_shipped_profile_names_the_robot() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../robots/testquad.toml");
        let text = std::fs::read_to_string(path).unwrap();
        let cfg = AppConfig::from_toml(&text).unwrap();
        assert_eq!(cfg.name, "testquad");
    }

    /// **同梱プロファイルのモデルパスが、組み込みの既定と揃っていること。**
    ///
    /// submodule を models/namiashi/ へ移したとき、既定値だけ直して
    /// プロファイル本体を直し忘れ、`dump` が「読み込みに失敗」で落ちた。
    /// 2 か所にある以上、揃っていることを試験で押さえる。
    #[test]
    fn the_shipped_profile_points_at_the_same_model_as_the_default() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../robots/testquad.toml");
        let text = std::fs::read_to_string(path).unwrap();
        let cfg = AppConfig::from_toml(&text).unwrap();
        assert_eq!(cfg.control.model, default_model_path());
    }

    /// **ブリッジ越しのプロファイルが読めること。**
    ///
    /// この形の機体は配線もモータ id も校正値も持たない。「[hardware] に
    /// モータが無い設定は設定として認めない」という検証が効いたままだと、
    /// ここで弾かれる。
    ///
    /// **実機のプロファイルは機体側のリポジトリにあるので、ここでは書式だけ
    /// を見る。** 見ているのは設定の読み書きであって、特定の機体の値ではない。
    #[test]
    fn a_profile_for_a_robot_behind_a_bridge_loads() {
        let text = r#"
name = "bridged"
[control]
model = "models/testquad/testquad.misa"
[hardware]
kind = "ros2"
namespace = "/bridged"
[[aux]]
joint = "FL_wheel_joint"
role = "wheel"
"#;
        let cfg = AppConfig::from_toml(text).expect("ブリッジ越しのプロファイルが読めない");
        assert_eq!(cfg.name, "bridged");
        assert_eq!(cfg.aux.len(), 1);
        assert!(
            cfg.hardware.serial().is_err(),
            "ブリッジ越しの構成が serial として読めてしまっている"
        );
        // 制御周期の上限はバスの周期ではなく向こうが決める。
        assert_eq!(cfg.hardware.max_control_rate_hz(), None);
        // MIT ゲインは既定が入る（0 だと脱力したまま崩れるので）。
        let g = cfg.hardware.mit_gains().expect("ブリッジ越しならゲインを持つ");
        assert!(g.validate().is_ok());
    }

    /// **傾きのしきい値は機体ごとに違う。** 固定値にすると、意図して
    /// 大きく傾ける機体（0.6 rad）で指令どおりの姿勢が転倒扱いになり、
    /// あまり傾けない機体（0.20 rad）では倒れてから気づく。
    /// 姿勢指令の上限（と、明示的な傾きのしきい値）だけを差し替えた設定。
    fn tilt_cfg(attitude_max_rad: f64, max_tilt_rad: Option<f64>) -> AppConfig {
        AppConfig {
            control: ControlConfig {
                max_tilt_rad,
                ..Default::default()
            },
            gait: GaitTuning {
                body_attitude_max_rad: attitude_max_rad,
                ..Default::default()
            },
            ..Default::default()
        }
    }

    #[test]
    fn the_tilt_limit_is_derived_from_how_far_the_body_is_tilted_on_purpose() {
        assert!((tilt_cfg(0.20, None).max_tilt_rad() - 0.50).abs() < 1e-12, "あまり傾けない機体");
        assert!((tilt_cfg(0.6, None).max_tilt_rad() - 0.9).abs() < 1e-12, "大きく傾ける機体");
        // 姿勢を振らない機体でも 0.5 rad を下回らない。
        assert!((tilt_cfg(0.0, None).max_tilt_rad() - 0.5).abs() < 1e-12);
        // 導出値は必ず姿勢指令の上限より外側。
        for max in [0.0, 0.1, 0.2, 0.6, 1.0] {
            assert!(tilt_cfg(max, None).max_tilt_rad() > max, "{max}");
        }
    }

    /// 明示的に書いた値が姿勢指令の上限以下なら、設定として認めない。
    #[test]
    fn a_tilt_limit_inside_the_attitude_command_is_rejected() {
        let e = tilt_cfg(0.6, Some(0.5)).validate().expect_err("弾かれていない");
        assert!(e.contains("max_tilt_rad"), "{e}");
        // 0 は「無効にする」なので通る。
        let off = tilt_cfg(0.6, Some(0.0));
        off.validate().expect("0 は無効化として認める");
        assert_eq!(off.max_tilt_rad(), 0.0);
    }

    /// **同梱のプロファイルはどれも、導出値が姿勢指令の外側にある。**
    ///
    /// 機体ごとのプロファイルは別リポジトリにもあるので、ここで見るのは
    /// `robots/` に入っているものだけ。あちらは あちらで同じ試験を持つ。
    #[test]
    fn every_shipped_profile_reports_a_tilt_beyond_its_attitude_command() {
        let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../robots");
        let mut seen = 0;
        for entry in std::fs::read_dir(dir).expect("robots/ が読めません") {
            let path = entry.unwrap().path();
            if path.extension().and_then(|e| e.to_str()) != Some("toml") {
                continue;
            }
            seen += 1;
            let name = path.file_stem().unwrap().to_string_lossy().to_string();
            let text = std::fs::read_to_string(&path).expect("プロファイルが読めません");
            let cfg = AppConfig::from_toml(&text).expect("プロファイルが読めない");
            assert!(
                cfg.max_tilt_rad() > cfg.gait.body_attitude_max_rad,
                "{name}: 傾きの報告 {} が姿勢指令の上限 {} の内側",
                cfg.max_tilt_rad(),
                cfg.gait.body_attitude_max_rad
            );
        }
        assert!(seen > 0, "robots/ にプロファイルが 1 枚も無い");
    }

    #[test]
    fn the_shipped_config_still_loads() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../robots/testquad.toml");
        let text = std::fs::read_to_string(path).expect("robots/testquad.toml が読めません");
        AppConfig::from_toml(&text).expect("同梱の設定が読めなくなっている");
    }
    use super::*;

    #[test]
    fn default_config_is_valid() {
        AppConfig::default().validate().unwrap();
    }

    #[test]
    fn default_config_round_trips_through_toml() {
        let cfg = AppConfig::default();
        let back = AppConfig::from_toml(&cfg.to_toml().unwrap()).unwrap();
        assert_eq!(cfg, back);
    }

    /// 設定ファイルを書かずに起動できること。
    ///
    /// **`from_toml("")` ではない。** `--config` を付けない経路は
    /// `AppConfig::default()` を直接使う（`main::load_config`）ので、
    /// 空 TOML が通るかどうかとは無関係。かつてこのテストは
    /// `from_toml("")` を見ており、**「TOML なら何でも設定として通る」
    /// という穴の方を守っていた**。
    #[test]
    fn the_defaults_are_usable_without_a_config_file() {
        AppConfig::default().validate().unwrap();
    }

    #[test]
    fn control_rate_above_the_bus_rate_is_rejected() {
        let mut cfg = AppConfig::default();
        cfg.control.rate_hz = cfg.hardware.max_control_rate_hz().unwrap() * 2.0;
        assert!(cfg.validate().is_err());
    }
}
