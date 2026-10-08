//! 操縦者の意図。
//!
//! **チャンネル番号ではなく意味を運ぶ。** どのスイッチが何段かを知っている
//! のは入力側（S.BUS のマッピング）だけで、ここから先は「歩けと言われた」
//! 「脱力しろと言われた」しか見えない。こうしておくと、プロポ・ゲームパッド・
//! キーボード・スクリプト・ネットワークが同じ穴に入り、シミュレータや CI が
//! 台本を流し込めるようになる。

use serde::{Deserialize, Serialize};

use crate::time::Time;

/// 胴体速度の指令。既に実単位へスケール済み。
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Velocity {
    pub vx_m_s: f64,
    pub vy_m_s: f64,
    pub wz_rad_s: f64,
}

impl Velocity {
    pub const ZERO: Velocity = Velocity {
        vx_m_s: 0.0,
        vy_m_s: 0.0,
        wz_rad_s: 0.0,
    };

    /// 厳密にゼロか。
    ///
    /// **等値比較であることに意味がある。** 歩容はちょうど 0 になった瞬間に
    /// 全脚を接地へスナップさせるので、スティックが中立を通過するたびに
    /// 立脚静止へ落ちる。それを鈍らせるのは速度ランプ（時間的ヒステリシス）の
    /// 仕事で、ここで閾値を持たせて誤魔化す場所ではない。
    pub fn is_zero(&self) -> bool {
        self.vx_m_s == 0.0 && self.vy_m_s == 0.0 && self.wz_rad_s == 0.0
    }
}

/// どこまで動いてよいかの要求。
///
/// 並び順が**活動度の低い順**になっていることに意味がある。受信が切れた
/// ときのフェイルセーフは、この順序で**直前より上へ行かない**ことを保証する
/// （[`Self::capped_for_failsafe`]）。
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default, Serialize, Deserialize,
)]
#[serde(rename_all = "snake_case")]
pub enum ModeRequest {
    /// 脱力。
    #[default]
    Relax,
    /// 初期姿勢で保持。
    Stand,
    /// 歩行。
    Walk,
}

impl ModeRequest {
    /// 受信が切れたときに落とし込む先。**活動度を上げない。**
    ///
    /// | 直前 | 受信断後 | 理由 |
    /// |---|---|---|
    /// | `Relax` | `Relax` | **脱力中に受信が切れて立ち上がるのは危ない** |
    /// | `Stand` | `Stand` | 初期姿勢のまま保持 |
    /// | `Walk` | `Walk` | **速度だけ 0 にして、その場で立ったまま**保持 |
    ///
    /// つまり**モードは変えない**。速度をゼロにするのは [`Intent::failsafe`]
    /// の側。
    ///
    /// `Walk` を `Stand` へ丸めてはいけない。中段は「初期姿勢で保持」なので、
    /// 丸めると**歩行中に受信が切れた瞬間に初期姿勢へしゃがみ込む**。
    /// 求めているのは「速度 0・その場起立」。
    ///
    /// **脱力へ落とすのも禁止。** 荷重がかかった四足を脱力させると崩れる。
    pub fn capped_for_failsafe(self) -> Self {
        self
    }
}

/// 歩容の選択。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GaitSelect {
    #[default]
    Crawl,
    Walk,
    Trot,
}

impl GaitSelect {
    pub fn label(self) -> &'static str {
        match self {
            GaitSelect::Crawl => "Crawl",
            GaitSelect::Walk => "Walk",
            GaitSelect::Trot => "Trot",
        }
    }
}

/// 再生するポーズの枠。実際にどのポーズ名かはプロファイルが決める。
///
/// 番号にしているのは、`greeting` / `greeting_alt` のような**機体固有の名前を
/// この層に持ち込まない**ため。意味づけはプロファイルの仕事。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct PoseSlot(pub u8);

/// 歩容パラメータの実行中の上書き。
///
/// **`None` はプロファイルの値のまま。** 操縦側が値を持つのは、実機でも
/// シムでも「動かしながら詰める」のが歩容の直し方だから。歩容ごとに基準値が
/// 違う（trot と walk で周期が違う）ので、**歩容を切り替えたら上書きは捨てる**
/// のが呼び出し側の約束。
///
/// 範囲は [`GaitTune::clamped`] が持つ。**操縦側の刻みも制御側の丸めも同じ
/// 定数を使う**ので、画面に出ている値と歩容に入る値がずれない。
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct GaitTune {
    /// 1 周期の時間 [s]。**胴体の揺れをいちばん効かせる**（2 脚支持の時間が
    /// 長いほど、そのあいだに支持脚の対角線まわりへ落ちる量が増える）。
    pub cycle_period_s: Option<f64>,
    /// 遊脚の頂点の高さ [m]。
    pub swing_height_m: Option<f64>,
    /// 歩幅の上限 [m]。**速度から決まる着地点をここで丸める**ので、これを
    /// 下げると速度指令に届かなくなる。
    pub step_length_m: Option<f64>,
    /// 接地比 [0,1)。0.5 が trot、上げるほど接地している足が増える。
    pub duty_factor: Option<f64>,
}

impl GaitTune {
    /// 周期 [s] の範囲。
    pub const CYCLE_S: (f64, f64) = (0.20, 2.00);
    /// 遊脚高さ [m] の範囲。
    pub const SWING_M: (f64, f64) = (0.0, 0.15);
    /// 歩幅 [m] の範囲。
    pub const STEP_M: (f64, f64) = (0.01, 0.40);
    /// 接地比の範囲。
    pub const DUTY: (f64, f64) = (0.30, 0.95);

    /// 範囲へ丸める。**上書きしていない項目は上書きしていないまま。**
    pub fn clamped(self) -> Self {
        self.clamped_to(Self::CYCLE_S.1)
    }

    /// [`Self::clamped`] の、周期の上限だけを替えたもの。
    ///
    /// **ゆっくり歩かせたい機体はプロファイルで上限を上げる**（`gait.max_cycle_s`、
    /// または 2 s より長い基準の周期）。上限は [`Self::CYCLE_S`] の 2 s より下げない
    /// — 下げると、いまの操縦の刻みで届いていた値が届かなくなる。
    pub fn clamped_to(self, cycle_max_s: f64) -> Self {
        let c = |v: Option<f64>, (lo, hi): (f64, f64)| v.map(|x| x.clamp(lo, hi));
        Self {
            cycle_period_s: c(self.cycle_period_s, (Self::CYCLE_S.0, cycle_max_s.max(Self::CYCLE_S.1))),
            swing_height_m: c(self.swing_height_m, Self::SWING_M),
            step_length_m: c(self.step_length_m, Self::STEP_M),
            duty_factor: c(self.duty_factor, Self::DUTY),
        }
    }

    /// 何も上書きしていないか。
    pub fn is_empty(&self) -> bool {
        *self == Self::default()
    }
}

/// 全身制御（WBC）の出力の要求。**`None`（送らない）なら今のまま。**
///
/// 起動時の設定（`[wbc] enabled / output`）を実行中に替えるためのもの。
/// 操縦系が状態として持ち続けて毎周期送る（切り替わった瞬間だけ効く）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum WbcRequest {
    /// WBC を使わない（歩容の IK 出力をそのまま位置制御で流す）。
    Off,
    /// 位置出力（位置 PD + 前置トルク）。
    Position,
    /// トルク出力。**Plant が Torque を名乗らなければ拒否される。**
    Torque,
}

/// 歩容コントローラの要求。**`None` なら今のまま。** 立っている（歩容が
/// 止まって 4 脚接地）ときだけ切り替わる。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum GaitControllerRequest {
    Champ,
    Mpc,
}

/// 膝の曲がる向きの切り替え要求（前 2 脚・後 2 脚の向き）。
///
/// 表記は前から見た `前方: >> >< <> <<: 後方` — `<` が膝を後ろへ、`>` が前へ。
/// **立って止まっているときだけ**受け付け、脚を浮かせて膝を伸ばし切る
/// 振り付けを通って切り替わる（misa-runner の `Controller`）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum KneePatternRequest {
    /// `<<` 4 脚とも後ろ向き。
    BothBack,
    /// `<>` 前が後ろ向き・後ろが前向き。
    MammalianForward,
    /// `><` 前が前向き・後ろが後ろ向き。
    MammalianReverse,
    /// `>>` 4 脚とも前向き。
    BothForward,
}

/// 膝を反転する振り付けのやり方の切り替え要求（`gait.knee_flip_style`）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum KneeFlipStyleRequest {
    /// 立ったまま 1 脚ずつ（3 脚支持）。
    Stand,
    /// 車輪・腹に載せて 4 脚まとめて。
    Rest,
    /// 対角 2 脚ずつ（反転する脚は床を滑らせる）。
    Trot,
    /// 反転する脚を一斉に（床を滑らせる）。
    All,
    /// 一斉に伸ばして折り返す（Pitch 軸だけ）。
    Pitch,
}

impl KneeFlipStyleRequest {
    pub fn label(self) -> &'static str {
        match self {
            Self::Stand => "stand",
            Self::Rest => "rest",
            Self::Trot => "trot",
            Self::All => "all",
            Self::Pitch => "pitch",
        }
    }
    /// **普段使う 2 つだけを行き来する**（`stand` ↔ `pitch`）。
    ///
    /// 残る 3 つは条件が要る。`trot` は 2 点支持なので静的に釣り合わず
    /// 数秒しか持たない。`all` は足を床で滑らせる前提。`rest` は車輪と腹で
    /// 機体を支える。**選べる所に並べておくと、要らないときに押してしまう。**
    /// 出したいときは [`Self::next_any`]（キーボードでは `:`）。
    ///
    /// その 3 つのどれかに居るときは `stand` に戻る。
    pub fn next_common(self) -> Self {
        match self {
            Self::Stand => Self::Pitch,
            Self::Pitch => Self::Stand,
            // 隠しの 3 つからは、普段使う側へ降りる。
            Self::Trot | Self::All | Self::Rest => Self::Stand,
        }
    }

    /// stand → trot → all → pitch → rest → stand。**5 つ全部**。
    pub fn next_any(self) -> Self {
        match self {
            Self::Stand => Self::Trot,
            Self::Trot => Self::All,
            Self::All => Self::Pitch,
            Self::Pitch => Self::Rest,
            Self::Rest => Self::Stand,
        }
    }

    /// 普段使う 2 つ（`;` で巡回する側）か。
    pub fn is_common(self) -> bool {
        matches!(self, Self::Stand | Self::Pitch)
    }
}

impl KneePatternRequest {
    pub const ALL: [Self; 4] = [Self::BothBack, Self::MammalianForward, Self::MammalianReverse, Self::BothForward];
    pub fn label(self) -> &'static str {
        match self {
            Self::BothBack => "<<",
            Self::MammalianForward => "<>",
            Self::MammalianReverse => "><",
            Self::BothForward => ">>",
        }
    }
    pub fn parse(s: &str) -> Option<Self> {
        Self::ALL.iter().copied().find(|k| k.label() == s.trim())
    }
    /// `<<` → `<>` → `><` → `>>` → `<<`。
    pub fn next(self) -> Self {
        let i = Self::ALL.iter().position(|k| *k == self).unwrap_or(0);
        Self::ALL[(i + 1) % 4]
    }
    pub fn prev(self) -> Self {
        let i = Self::ALL.iter().position(|k| *k == self).unwrap_or(0);
        Self::ALL[(i + 3) % 4]
    }
}

/// 1 周期ぶんの意図。
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Intent {
    /// この意図の時刻。入力の古さの判定に使う。
    pub time: Time,
    pub velocity: Velocity,
    /// 胴体の目標姿勢 `[roll, pitch, yaw]` [rad]。
    pub body_attitude_rad: [f64; 3],
    /// 立ち高さの公称値からの差分 [m]。
    pub height_offset_m: f64,
    pub mode: ModeRequest,
    pub gait: GaitSelect,
    /// 立ち上がりで 1 回だけ効く、ポーズ再生の要求。
    pub play_pose: bool,
    /// どの枠を再生するか。
    ///
    /// **再生要求が無くても読める。** 操縦者は押す前に選択を確かめたいので
    /// （`misa-run sbus` の表示がそれ）、`play_pose` に畳んではいけない。
    pub pose_slot: PoseSlot,
    /// 胴体の傾きを打ち消すようにヘッド軸を動かすか（チキンヘッド）。
    pub stabilize_head: bool,
    /// 補助軸への要求または観測 [rad]。並びは
    /// [`crate::axis::AxisTable::aux`] と同じ。**駆動していない軸には
    /// 観測値が入る**（受信機直結の腕など）。
    pub aux_rad: Vec<Option<f64>>,
    /// **その場に留まれ**（世界座標の位置保持）。
    ///
    /// 立ち上がりで**いまいる場所を目標にする**。以後は速度指令の代わりに
    /// 「目標へ戻る速度」が歩容へ入る。false に戻すと目標を捨てて、また
    /// 速度指令で走る。
    ///
    /// **位置の基準は脚オドメトリの積算しか無い。** 滑りで誤差が溜まるので、
    /// 「押されて流されたぶんを数十秒のうちに戻す」用途（試験）向け。
    /// 分単位で置いておく錨には使えない。
    pub hold_position: bool,
    /// 操縦入力が生きているか。false なら [`Self::failsafe`] を通す。
    pub link_ok: bool,
    /// 歩容パラメータの上書き。**既定（すべて `None`）ではプロファイルの
    /// 値がそのまま効く**ので、上書きを送らない操縦系の挙動は変わらない。
    pub gait_tune: GaitTune,
    /// 全身制御の出力の切り替え。`None` で今のまま。
    #[serde(default)]
    pub wbc: Option<WbcRequest>,
    /// 歩容コントローラの切り替え。`None` で今のまま。
    #[serde(default)]
    pub gait_controller: Option<GaitControllerRequest>,
    /// 膝の曲がる向きの切り替え。`None` で今のまま。操縦系が状態として
    /// 持ち続けて毎周期送る（いまと同じ向きなら何も起きない）。
    #[serde(default)]
    pub knee_pattern: Option<KneePatternRequest>,
    /// 膝を反転する振り付けのやり方（stand / rest / trot）の切り替え。`None` で今のまま。
    /// 反転の最中は無視される（次の反転から効く）。
    #[serde(default)]
    pub knee_flip_style: Option<KneeFlipStyleRequest>,
    /// 膝の反転の 1 段の時間 [s]。`None` で今のまま。いま選んでいるやり方の
    /// （stand なら `knee_flip_stand_phase_s`、trot / rest なら `knee_flip_phase_s`）値を
    /// 置き替える。反転の最中は無視される。
    #[serde(default)]
    pub knee_flip_phase_s: Option<f64>,
}

impl Intent {
    /// 補助軸の要求または観測。並びは [`crate::axis::AxisTable::aux`] と同じ。
    ///
    /// 駆動していない軸には**観測値**が入る（受信機直結の腕など）ので、
    /// 「指令が無い」と「その軸が無い」の区別はここではなく
    /// [`crate::plant::PlantCaps::driven`] が持つ。
    pub fn aux(&self, index: usize) -> Option<f64> {
        self.aux_rad.get(index).copied().flatten()
    }

    /// 受信が切れたときの意図。
    ///
    /// **モードは変えず、速度と姿勢要求だけを落とす。** 立っているなら
    /// 立ったまま、脱力なら脱力のまま。トリガも落とすのは、切れた瞬間の
    /// 立ち上がりを演出の開始と誤読しないため。
    ///
    /// **歩容パラメータの上書きは持ち越す。** 切れた瞬間に基準値へ戻すと、
    /// 止まる途中で歩容の刻みが変わる（接地の予定と実際がずれる）。
    pub fn failsafe(&self) -> Self {
        Self {
            velocity: Velocity::ZERO,
            body_attitude_rad: [0.0; 3],
            mode: self.mode.capped_for_failsafe(),
            play_pose: false,
            stabilize_head: false,
            link_ok: false,
            ..self.clone()
        }
    }
}

/// 意図を作るもの。
///
/// **チャンネル番号を知っているのは実装だけ。** プロポ・ゲームパッド・
/// キーボード・台本・ネットワークが同じ穴に入るので、シミュレータや CI は
/// 台本を流し込める。
pub trait Pilot {
    /// この周期の意図。`now` は [`crate::plant::Plant`] が供給した時刻。
    ///
    /// **入力が切れていても意図は返す。** 何も返さない選択肢を作ると、
    /// 呼び出し側が「前回の意図を使い回す」ことになり、受信断で速度が
    /// 残り続ける。切れたことは [`Intent::link_ok`] で伝える。
    fn poll(&mut self, now: Time) -> Intent;

    /// 操縦者が終了を求めたか。**呼び出し側はこれを見てループを抜ける。**
    ///
    /// キーボードのように**端末を raw モードにする入力では Ctrl-C が
    /// SIGINT にならない**ので、これを見ないと止める手段が無くなる
    /// （raw モードのまま殺すと、そのシェルはエコーも改行も効かなくなる）。
    /// 既定は false。
    fn quit_requested(&self) -> bool {
        false
    }

    /// 状態表示に添える 1 行。受信の生きの良さなど、**この入力にしか
    /// 分からないこと**を書く。既定は空。
    fn status_line(&self) -> String {
        String::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn walking() -> Intent {
        Intent {
            velocity: Velocity {
                vx_m_s: 0.2,
                vy_m_s: 0.1,
                wz_rad_s: 0.3,
            },
            body_attitude_rad: [0.1, 0.2, 0.3],
            mode: ModeRequest::Walk,
            play_pose: true,
            pose_slot: PoseSlot(1),
            stabilize_head: true,
            link_ok: true,
            ..Intent::default()
        }
    }

    /// **受信断でモードを変えない。**
    ///
    /// かつて一律「起立」を返しており、脱力中に受信が切れると立ち上がって
    /// いた。逆に `Stand` へ丸めるのも誤りで、歩行中の受信断でしゃがみ込む。
    #[test]
    fn losing_the_link_stops_the_robot_without_changing_its_mode() {
        let f = walking().failsafe();
        assert_eq!(f.mode, ModeRequest::Walk);
        assert!(f.velocity.is_zero());
        assert_eq!(f.body_attitude_rad, [0.0; 3]);
        assert!(!f.link_ok);
    }

    #[test]
    fn losing_the_link_does_not_fire_a_pose() {
        let f = walking().failsafe();
        assert!(!f.play_pose);
        // どの枠が選ばれているかは残る。落とすのは「いま撃て」のほうだけ。
        assert_eq!(f.pose_slot, PoseSlot(1));
        assert!(!f.stabilize_head);
    }

    #[test]
    fn the_failsafe_never_raises_activity() {
        for m in [ModeRequest::Relax, ModeRequest::Stand, ModeRequest::Walk] {
            let before = Intent {
                mode: m,
                ..Intent::default()
            };
            assert!(before.failsafe().mode <= m, "{m:?} で活動度が上がった");
        }
    }

    /// 速度ゼロの判定は厳密な等値であること。歩容がそれを前提にしている。
    #[test]
    fn zero_velocity_is_an_exact_comparison() {
        assert!(Velocity::ZERO.is_zero());
        assert!(!Velocity {
            vx_m_s: 1e-12,
            ..Velocity::ZERO
        }
        .is_zero());
    }
}
