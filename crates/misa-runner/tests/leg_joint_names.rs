//! 脚の関節名をプロセスの表へ入れる試験。
//!
//! 表はプロセスで 1 つ（`misa_hal::joint::set_joint_names`）なので、書き換える試験は
//! ここ（別プロセスで走る結合試験）に置き、単体試験の既定の表を汚さない。
//! 1 つの関数にまとめているのも同じ理由（同じプロセスの試験は並列に走る）。

use misa_runner::misa_hal::joint::{joint_names, lookup, set_joint_names, LegSlot};
use misa_runner::AppConfig;

fn yaw_leg_names() -> [[String; 3]; 4] {
    LegSlot::ALL.map(|l| {
        ["hip_yaw", "thigh_pitch", "calf_pitch"].map(|k| format!("{}_{k}_joint", l.prefix()))
    })
}

#[test]
fn the_table_takes_one_robot_per_process_and_the_model_must_agree() {
    // 重複は入れない（入れる前に弾くので、表はまだ既定のまま）。
    let mut dup = yaw_leg_names();
    dup[1][0] = dup[0][0].clone();
    assert!(set_joint_names(dup).is_err());
    assert_eq!(joint_names()[0][0], "FL_hip_joint");

    set_joint_names(yaw_leg_names()).unwrap();
    assert_eq!(joint_names()[3][1], "RR_thigh_pitch_joint");
    assert_eq!(lookup("FR_calf_pitch_joint"), Some((LegSlot::Fr, 2)));
    assert_eq!(lookup("FR_calf_joint"), None);
    // 同じ名前なら何度でも通る。違う名前の 2 回目は弾く。
    set_joint_names(yaw_leg_names()).unwrap();
    let mut other = yaw_leg_names();
    other[0][0] = "FL_other_joint".into();
    assert!(set_joint_names(other).is_err());

    // 表とプロファイルは hip ヨーの脚の名前、モデル（testquad）は従来の名前 → 起動しない。
    let mut cfg = AppConfig::default();
    cfg.control.model =
        format!("{}/../../models/testquad/testquad.misa", env!("CARGO_MANIFEST_DIR"));
    cfg.control.leg_joint_names.hip = "{leg}_hip_yaw_joint".into();
    cfg.control.leg_joint_names.thigh = "{leg}_thigh_pitch_joint".into();
    cfg.control.leg_joint_names.calf = "{leg}_calf_pitch_joint".into();
    let e = misa_runner::robot::load_from_config(&cfg).err().expect("通ってはいけない");
    assert!(e.contains("モデルと合いません") && e.contains("FL_hip_yaw_joint"), "{e}");
}
