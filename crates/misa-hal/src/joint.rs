//! 関節の並び順とコマンド／状態の値型。
//!
//! 並び順は **`quadruped_gait::LegId::ALL` と同じ FL, FR, RL, RR**、脚内は
//! hip, thigh, calf。基板の LEG1..4 コネクタもこの順に割り当てる（`config` で
//! 変更可）。ここを 1 か所に固定しておかないと、モデル・ゲイト・実機配線の
//! 3 つの並びが独立にずれて、症状が「片脚だけ挙動がおかしい」になる。

/// 脚のスロット番号。`quadruped_gait::LegId` と同じ並び。
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[repr(usize)]
pub enum LegSlot {
    Fl = 0,
    Fr = 1,
    Rl = 2,
    Rr = 3,
}

impl LegSlot {
    pub const ALL: [LegSlot; 4] = [LegSlot::Fl, LegSlot::Fr, LegSlot::Rl, LegSlot::Rr];

    pub const fn index(self) -> usize {
        self as usize
    }

    /// モデル／URDF の接頭辞（`FL_hip_joint` の `FL`）。
    pub const fn prefix(self) -> &'static str {
        match self {
            LegSlot::Fl => "FL",
            LegSlot::Fr => "FR",
            LegSlot::Rl => "RL",
            LegSlot::Rr => "RR",
        }
    }

    pub fn from_prefix(s: &str) -> Option<LegSlot> {
        match s {
            "FL" => Some(LegSlot::Fl),
            "FR" => Some(LegSlot::Fr),
            "RL" => Some(LegSlot::Rl),
            "RR" => Some(LegSlot::Rr),
            _ => None,
        }
    }
}

/// 脚内の関節種別。RS485 のモータ id 1,2,3 に対応する既定の並び。
pub const LEG_JOINT_KINDS: [&str; 3] = ["hip", "thigh", "calf"];

/// 12 個の脚関節名の**既定**（`[leg][kind]`）。いま効いている表は [`joint_names`]。
pub const JOINT_NAMES: [[&str; 3]; 4] = [
    ["FL_hip_joint", "FL_thigh_joint", "FL_calf_joint"],
    ["FR_hip_joint", "FR_thigh_joint", "FR_calf_joint"],
    ["RL_hip_joint", "RL_thigh_joint", "RL_calf_joint"],
    ["RR_hip_joint", "RR_thigh_joint", "RR_calf_joint"],
];

/// プロファイルが選んだ脚関節名（[`set_joint_names`]）。未設定なら [`JOINT_NAMES`]。
static SELECTED: std::sync::OnceLock<[[&'static str; 3]; 4]> = std::sync::OnceLock::new();

/// いま効いている 12 個の脚関節名（`[leg][kind]`）。
///
/// **機体ごとに違う。** hip ロールの脚の機体は `FL_hip_joint` …、hip ヨーの脚の機体（例）は
/// `FL_hip_yaw_joint` / `FL_thigh_pitch_joint` / `FL_calf_pitch_joint`。プロファイルの
/// `control.leg_joint_names` から起動時に 1 回だけ決める（[`set_joint_names`]）。
/// 並び（FL, FR, RL, RR × hip, thigh, calf）は名前に依らず固定。
pub fn joint_names() -> &'static [[&'static str; 3]; 4] {
    SELECTED.get().unwrap_or(&JOINT_NAMES)
}

/// 脚関節名を決める。**プロセスで 1 回だけ**（いまの表と同じ名前なら何度でも通る）。
///
/// 表をプロセス全体で 1 つにしているのは、関節名で引く場所（ポーズ・軸表・WBC・
/// 推定器・可動域）が十数か所に散っていて、どこかが古い表を見ると「片脚だけ
/// 可動域の検査が黙って抜ける」になるから。違う名前で 2 回目を呼ぶとエラー。
pub fn set_joint_names(names: [[String; 3]; 4]) -> Result<(), String> {
    let current = joint_names();
    let same = (0..4).all(|l| (0..3).all(|k| names[l][k] == current[l][k]));
    if same {
        return Ok(());
    }
    let mut seen = std::collections::BTreeSet::new();
    for name in names.iter().flatten() {
        if name.is_empty() || name == ARM_JOINT_NAME || !seen.insert(name.as_str()) {
            return Err(format!("脚の関節名 {name:?} が空か、重複か、腕の名前と同じです"));
        }
    }
    let leaked = names.map(|leg| leg.map(|s| &*Box::leak(s.into_boxed_str())));
    SELECTED.set(leaked).map_err(|_| {
        format!(
            "脚の関節名はもう {:?} に決まっています（1 プロセスで 1 つの機体だけ）",
            joint_names()
        )
    })
}

/// 腕（RC サーボ）の関節名。
pub const ARM_JOINT_NAME: &str = "arm_pitch_joint";

/// 関節名 → (脚スロット, 脚内 index)。腕や未知の名前には `None`。
/// 名前は [`joint_names`]（プロファイルが選んだ表）で引く。
pub fn lookup(joint_name: &str) -> Option<(LegSlot, usize)> {
    let names = joint_names();
    for leg in LegSlot::ALL {
        for (k, name) in names[leg.index()].iter().enumerate() {
            if *name == joint_name {
                return Some((leg, k));
            }
        }
    }
    None
}

/// 1 関節に対する指令。
///
/// 位置と（将来の）トルクを両方持つのは、モードを跨いだ切り替えで前回値が
/// 消えないようにするため。実際にどちらが使われるかは [`JointMode`] が決める。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointCommand {
    pub mode: JointMode,
    /// モデル座標系の関節角 (rad)。符号・オフセットの実機変換は HAL 側で行う。
    pub position_rad: f64,
    /// 位置制御時の速度上限 (rad/s、出力軸)。
    pub max_speed_rad_s: f64,
    /// トルク指令 (N·m、出力軸)。`JointMode::Torque` のときだけ使う。
    pub torque_nm: f64,
    /// 速度指令 (rad/s、出力軸)。`JointMode::Velocity` のときだけ使う。
    ///
    /// **`max_speed_rad_s` とは別物。** あちらは位置制御で「何 rad/s まで
    /// 出してよいか」の上限で、こちらは「何 rad/s で回せ」という目標。
    /// 同じフィールドに載せると、モードを跨いだ切り替えで意味が変わる。
    pub velocity_rad_s: f64,
}

impl Default for JointCommand {
    fn default() -> Self {
        Self {
            mode: JointMode::Idle,
            position_rad: 0.0,
            max_speed_rad_s: 0.0,
            torque_nm: 0.0,
            velocity_rad_s: 0.0,
        }
    }
}

/// 1 関節の制御モード。
///
/// `Idle` はモータへ何も送らず状態だけ読む。初期化直後と非常停止後の既定値で、
/// 「まだ誰も指令を書いていないスロット」がいきなり 0 rad へ動くことがないよう
/// にするための状態でもある。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JointMode {
    Idle,
    Position,
    /// 速度制御（LKMTech の `0xA2`）。`velocity_rad_s` を見る。
    ///
    /// **位置のフレーム確立を待たない。** 速度指令は絶対角との対応が
    /// 付いていなくても意味を持つ（`0xA4` の位置指令とは違う）。
    Velocity,
    Torque,
}

/// 1 関節の実測値。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointState {
    /// モデル座標系の関節角 (rad)。
    pub position_rad: f64,
    pub velocity_rad_s: f64,
    pub torque_nm: f64,
    pub temperature_c: f64,
    /// 直近のトランザクションが成功したか。false の値は古い可能性がある。
    pub ok: bool,
}

impl Default for JointState {
    fn default() -> Self {
        Self {
            position_rad: 0.0,
            velocity_rad_s: 0.0,
            torque_nm: 0.0,
            temperature_c: 0.0,
            ok: false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn joint_names_follow_the_legid_order() {
        // quadruped_gait::LegId::ALL と同じ並びであることを名前で固定する。
        assert_eq!(JOINT_NAMES[LegSlot::Fl.index()][0], "FL_hip_joint");
        assert_eq!(JOINT_NAMES[LegSlot::Rr.index()][2], "RR_calf_joint");
    }

    #[test]
    fn lookup_round_trips_every_leg_joint() {
        for leg in LegSlot::ALL {
            for (k, name) in JOINT_NAMES[leg.index()].iter().enumerate() {
                assert_eq!(lookup(name), Some((leg, k)), "{name}");
            }
        }
        assert_eq!(lookup(ARM_JOINT_NAME), None);
    }

    #[test]
    fn prefix_round_trips() {
        for leg in LegSlot::ALL {
            assert_eq!(LegSlot::from_prefix(leg.prefix()), Some(leg));
        }
    }
}
