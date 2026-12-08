# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Message catalogue (English / Traditional Chinese) and translatable messages (pure, no ROS).

The backend never builds sentences: it returns ``Msg(key, **params)``.  ``Msg`` is a ``str``
(its value is the English text, so logs and exceptions stay readable) that also carries
``key`` and ``params``; the GUI and CLI render it in the selected language with ``tr_msg``.
"""
from __future__ import annotations

import locale
import os
from typing import Any, Dict

LANGS = ("en", "zh_TW")
LANG_NAMES = {"en": "English", "zh_TW": "繁體中文"}
_lang = "en"

NO_STOP_EN = ("The tool can no longer command a stop: check the arm NOW with the robot's E-stop / teach pendant.")
NO_STOP_ZH = "本工具已無法下達停止指令，請立即以機器人急停 / 教導器確認手臂狀態。"

EN: Dict[str, str] = {
    # ------------------------------------------------------------------ backend messages
    "m.stopped": "Stopped",
    "m.server_gone": "action server disappeared (move_group may have stopped)",
    "m.js_missing_joint": "/joint_states has no joint {joint}",
    "m.js_stale": "/joint_states is stale ({joint} not updated for {age:.1f} s > {max:.1f} s); planning/execution refused",
    "m.tf_unavailable": "TF {parent} -> {child} not available",
    "m.limit": "{joint} = {value:.1f}° outside limits [{lo:.1f}, {hi:.1f}]",
    "m.jump_m": "{joint} changes {value:.0f} mm > {thr:.0f} mm",
    "m.jump_deg": "{joint} changes {value:.0f}° > {thr:.0f}°",
    "m.group_joints_failed": "cannot get the joints of group '{group}' from MoveIt ({why}); set the joint_names parameter",
    "m.centre_joints_unknown_away": "centre joint configuration unknown (old pose-set format) and the arm is not at the "
                                    "centre pose ({mm:.1f} mm / {deg:.1f}° away): move the arm to the centre and press "
                                    "'Use current pose as centre', or use a pose set that contains centre_joints",
    "m.no_centre_joints": "centre joint configuration not recorded",
    "m.far_from_centre": "the arm is too far from the centre configuration ({desc}): use 'Return to centre' "
                         "(preview, then execute) first",
    "m.ik_service_missing": "IK service {name} not available",
    "m.ik_timeout": "IK service timed out",
    "m.ik_failed": "IK failed: {code}",
    "m.no_poses": "no sample poses generated yet",
    "m.centre_no_ik": "no IK solution for the centre pose ({why})",
    "m.centre_ik_mismatch": "centre IK solution differs from the recorded centre configuration ({desc}); check refused",
    "m.out_of_limits": "outside joint limits: {detail}",
    "m.joint_jump": "joint jump too large: {desc}",
    "m.max_joint_change": "max joint change {deg:.0f}°",
    "m.check_stopped": "check stopped",
    "m.movegroup_missing": "MoveGroup action not available",
    "m.plan_rejected": "planning request rejected or timed out",
    "m.plan_interrupted": "planning interrupted: {detail}",
    "m.plan_timeout": "planning timed out",
    "m.plan_failed": "planning failed: {code}",
    "m.plan_empty": "planning returned an empty trajectory",
    "m.not_ik_checked": "this pose has not passed the IK/collision check",
    "m.planned": "planned: {points} points, {secs:.1f} s",
    "m.start_mismatch": "plan start does not match the current state ({joint} differs by {deg:.2f}°); plan again",
    "m.motion_disabled": "execute_motion=false: execution refused (planning/preview only)",
    "m.plan_expired": "preview expired ({age:.0f} s > {max:.0f} s); plan again",
    "m.exec_missing": "ExecuteTrajectory action not available",
    "m.exec_send_timeout": "execute request timed out (stop sent). " + NO_STOP_EN,
    "m.exec_rejected": "execute request rejected",
    "m.stop_no_ack": "stop requested but move_group did not respond within {secs:.0f} s. " + NO_STOP_EN,
    "m.exec_server_gone": "ExecuteTrajectory action server disappeared (move_group may have stopped). " + NO_STOP_EN,
    "m.exec_timeout": "execution timed out (stop and cancel sent); check the arm state",
    "m.exec_failed": "execution failed: {code}",
    "m.stopped_after_finish": "stopped (the trajectory had already finished)",
    "m.exec_not_checked": "this pose has not passed the IK/collision check; execution refused",
    "m.no_plan": "no successful plan for this pose; preview it first",
    "m.goal_error": "goal error too large: {joint} {deg:.2f}°",
    "m.reached": "reached (error {deg:.3f}°)",
    "m.centre_path": "path to centre: {secs:.1f} s",
    "m.preview_centre_first": "preview the return-to-centre path first",
    "m.sample_disabled": "sampling disabled (sample_mode=none)",
    "m.trigger_unset": "sample_mode=trigger but trigger_service is not set",
    "m.eh_missing": "easy_handeye2_msgs not found (not installed or not sourced)",
    "m.client_failed": "cannot create client {name}: {detail}",
    "m.service_missing": "service {name} not available",
    "m.service_timeout": "service {name} timed out",
    "m.eh_sampled": "sample taken ({n} in total)",
    "m.tracking_unset": "tracking_base_frame / tracking_marker_frame not set",
    "m.marker_tf_missing": "TF {cam} -> {marker} not available: {detail}",
    "m.marker_too_few": "only {n} {cam}->{marker} TF updates within {window:.1f} s (is the target detected?)",
    "m.marker_stale": "newest {cam}->{marker} TF is {age:.2f} s old (> tf_max_age {max} s)",
    "m.marker_unstable": "target pose not stable: max deviation {mm:.2f} mm / {deg:.3f}° over {n} updates "
                         "(limit {tmm} mm / {tdeg}°)",
    "m.no_det_status": "no detector status for this image (is detector_status_topic correct?)",
    "m.det_quality": "detector quality too low: {n} markers, RMS {rms:.2f} px ({reason})",
    "m.robot_tf_at_time": "cannot get {base}->{eff} TF at the image time: {detail}",
    "m.sampled": "sample #{n} taken (stability {mm:.2f} mm / {deg:.3f}°)",
    "m.sampled_det": "sample #{n} taken (stability {mm:.2f} mm / {deg:.3f}°, {markers} markers, RMS {rms:.2f} px)",
    "m.calib_degenerate": "rotation diversity too small: RMS rotation about the 2nd axis {deg:.2f}° < {min}° "
                          "(rotations are about a single axis; add rx/ry/rz variety)",
    "m.calib_too_few": "need at least {min} samples (have {n})",
    "m.calib_failed": "cannot compute: {detail}",
    "m.calib_done": "calibration computed ({n} samples)",
    "m.saved_samples": "saved {n} samples to {path}",
    "m.saved_samples_result": "saved {n} samples and the result to {path}",
    "m.load_mismatch": "file setup/frames ({setup}, {frames}) do not match the current settings",
    "m.loaded_samples": "loaded {n} samples",
    "m.eh_server_hint": "service {name} not available (is the easy_handeye2 handeye_server running?)",
    "m.eh_invalid": "easy_handeye2 could not compute a valid calibration ({n} samples)",
    "m.eh_result": "calibration computed (name {name}, {type}, {n} samples)\n  translation [m]: {tx:.4f}, {ty:.4f}, "
                   "{tz:.4f}\n  quaternion xyzw: {qx:.5f}, {qy:.5f}, {qz:.5f}, {qw:.5f}\n  RPY [deg]: {r:.2f}, "
                   "{p:.2f}, {y:.2f}",
    "m.eh_save_failed": "easy_handeye2 save failed (compute the calibration first?)",
    "m.eh_saved": "calibration saved: {path}",
    "m.skipped_not_moved": "skipped by the operator (not moved)",
    "m.skipped_no_sample": "reached; sample skipped by the operator",
    "m.sample_failed": "sample failed: {why}",
    "m.joint_deg": "{joint} {value:+.1f}°",
    "m.joint_mm": "{joint} {value:+.1f} mm",
    "m.path_empty": "the planned trajectory is empty",
    "m.path_joint_missing": "the planned trajectory has no value for joint {joint}",
    "m.path_nonfinite": "the planned trajectory has a non-finite value for joint {joint}",
    "m.path_discontinuous": "the planned trajectory jumps between two points ({detail})",
    "m.path_limit": "the planned path leaves the joint limits: {joint} = {value:.1f}° at point {point} (limits [{lo:.1f}, {hi:.1f}])",
    "m.path_limit_m": "the planned path leaves the joint limits: {joint} = {value:.1f} mm at point {point} (limits [{lo:.1f}, {hi:.1f}])",
    "m.path_goal_mismatch": "the planned path does not end at the goal ({detail})",
    "m.path_excursion": "the planned path swings {joint} {value:.0f}° beyond its start/goal span (limit {thr:.0f}°); plan again or add room around the arm",
    "m.path_excursion_m": "the planned path moves {joint} {value:.0f} mm beyond its start/goal span (limit {thr:.0f} mm)",
    "m.path_far_from_centre": "the planned path leaves the centre configuration's neighbourhood ({desc})",
    "m.move_too_long": "this move is too long ({desc}); return to the centre first",
    "m.centre_joints_mismatch": "the recorded centre configuration does not match the group joints (missing: {missing}; unknown: {extra}); capture the centre again",
    "m.joint_names_mismatch": "joint_names {given} differ from the joints of group '{group}' in the SRDF {srdf}",
    "m.no_group_joints": "the planning group's joints are unknown; nothing may move",
    "m.start_mismatch_m": "plan start does not match the current state ({joint} differs by {mm:.2f} mm); plan again",
    "m.goal_error_m": "goal error too large: {joint} {mm:.2f} mm",
    "m.cli_interrupted": "interrupted ({signal}): software stop sent; this is not a safety stop",
    "m.limit_m": "{joint} = {value:.1f} mm outside limits [{lo:.1f}, {hi:.1f}]",
    "m.user_limit": "{joint} = {value:.1f}° outside the user range [{lo:.1f}, {hi:.1f}]",
    "m.user_limit_m": "{joint} = {value:.1f} mm outside the user range [{lo:.1f}, {hi:.1f}]",
    "m.path_user_limit": "the planned path leaves the user range: {joint} = {value:.1f}° at point {point} (range [{lo:.1f}, {hi:.1f}])",
    "m.path_user_limit_m": "the planned path leaves the user range: {joint} = {value:.1f} mm at point {point} (range [{lo:.1f}, {hi:.1f}])",
    "m.ik_choice": "max joint change {deg:.0f}°; IK solution {chosen} of {n} candidates, weighted cost {cost:.3f}",
    "m.centre_outside_user_limit": "WARNING: the current configuration is already outside the user range: {detail}",
    "m.user_ranges_unapplied": "configured joint range for {joints} cannot be applied (no URDF on {topic}, or it has no "
                               "such joint); checking, planning and execution refused",
    "m.limits_unknown": "joint types and limits unknown (no URDF for the group joints on {topic}); execution refused",
    "m.cli_still_stopping": "{signal} again: still stopping, waiting for MoveIt to report the halt",
    "m.overrides_unapplied": "user ranges NOT APPLIED (no URDF or unknown joint): {ranges}; joint weights: {weights}",
    "m.overrides": "user ranges: {ranges}; joint weights: {weights}",
    "m.ik_none_valid": "{first}; the other IK solutions fail too ({second})",
    # ------------------------------------------------------------------ result report
    "r.setup.eye_on_base": "eye-on-base (camera fixed, target on the arm)",
    "r.setup.eye_in_hand": "eye-in-hand (camera on the arm, target fixed)",
    "r.transform.eye_on_base": "base -> camera",
    "r.transform.eye_in_hand": "effector -> camera",
    "r.header": "{setup}, method {method}, {n} samples",
    "r.transform": "{name}: t [m] = {tx:.5f} {ty:.5f} {tz:.5f}; q xyzw = {qx:.6f} {qy:.6f} {qz:.6f} {qw:.6f}",
    "r.residual": "residual: RMS {rms_mm:.2f} mm / {rms_deg:.3f}°, max {max_mm:.2f} mm / {max_deg:.3f}°, "
                  "outliers {outliers}",
    "r.loo": "leave-one-out spread: RMS {rms_mm:.2f} mm / {rms_deg:.3f}°, max {max_mm:.2f} mm / {max_deg:.3f}°",
    "r.diversity": "rotation diversity: 2nd-axis RMS {second:.1f}°, largest pair rotation {maxpair:.1f}°",
    "r.warning": "WARNING: {text}",
    "r.w.marginal_diversity": "rotation diversity is marginal ({deg:.1f}° on the 2nd axis)",
    "r.w.outliers": "outlier samples: {list}",
    "r.w.few_samples": "fewer than 8 samples: the leave-one-out spread is not very informative",
    "r.verdict.good": "GOOD",
    "r.verdict.marginal": "MARGINAL",
    "r.verdict.poor": "POOR",
    "r.verdict.line": "Verdict: {verdict} ({why})",
    "r.verdict.why_ok": "residual and leave-one-out within the 'good' thresholds",
    "r.verdict.why_resid": "residual RMS {mm:.2f} mm / {deg:.3f}°",
    "r.verdict.why_loo": "leave-one-out max {mm:.2f} mm / {deg:.3f}°",
    "r.verdict.why_outliers": "{n} outlier sample(s)",
    "r.verdict.why_diversity": "marginal rotation diversity",
    "r.sample_line": "  sample {i:2d}: {mm:7.2f} mm {deg:7.3f}°{flag}",
    "r.loo_none": "leave-one-out spread: not computed",
    "r.verdict.why_loo_none": "leave-one-out not computed (too few samples)",
    "r.verdict.why_loo_partial": "leave-one-out failed for {failed} of {total} subsets",
    "r.verdict.why_few": "{n} samples; 'good' needs at least {min}",
    "m.calib_unreliable": "solver method '{method}' is not reliable with OpenCV {version}; use one of: {available}",
    "r.outlier_flag": "  OUTLIER",
    "status.unchecked": "unchecked",
    "status.reachable": "reachable",
    "status.unreachable": "unreachable",
    "status.planned": "planned",
    "status.done": "done",
    "status.failed": "failed",
    "status.sample_failed": "sample failed",
    "status.skipped": "skipped",
}

ZH: Dict[str, str] = {
    "m.stopped": "已停止",
    "m.server_gone": "action server 已消失（move_group 可能已停止）",
    "m.js_missing_joint": "/joint_states 沒有關節 {joint}",
    "m.js_stale": "/joint_states 過舊（{joint} 已 {age:.1f} s 未更新 > {max:.1f} s），拒絕規劃/執行",
    "m.tf_unavailable": "TF {parent} -> {child} 無法取得",
    "m.limit": "{joint} = {value:.1f}° 超出極限 [{lo:.1f}, {hi:.1f}]",
    "m.jump_m": "{joint} 變化 {value:.0f} mm > {thr:.0f} mm",
    "m.jump_deg": "{joint} 變化 {value:.0f}° > {thr:.0f}°",
    "m.group_joints_failed": "無法從 MoveIt 取得 group '{group}' 的關節（{why}）；請設定參數 joint_names",
    "m.centre_joints_unknown_away": "中心關節組態未知（舊格式姿態組），且手臂不在中心姿態（差 {mm:.1f} mm / {deg:.1f}°）："
                                    "請把手臂移到中心後按「以目前姿態為中心」，或改用含 centre_joints 的姿態組",
    "m.no_centre_joints": "尚未記錄中心關節組態",
    "m.far_from_centre": "目前手臂組態與中心組態相差過大（{desc}）：請先「回到中心」（預覽後執行）",
    "m.ik_service_missing": "IK 服務 {name} 不存在",
    "m.ik_timeout": "IK 服務逾時",
    "m.ik_failed": "IK 失敗：{code}",
    "m.no_poses": "尚未產生取樣姿態",
    "m.centre_no_ik": "中心姿態無 IK 解（{why}）",
    "m.centre_ik_mismatch": "中心 IK 解與記錄的中心關節組態不符（{desc}），拒絕檢查",
    "m.out_of_limits": "超出關節極限：{detail}",
    "m.joint_jump": "關節跳動過大：{desc}",
    "m.max_joint_change": "最大關節變化 {deg:.0f}°",
    "m.check_stopped": "檢查被停止",
    "m.movegroup_missing": "MoveGroup action 不存在",
    "m.plan_rejected": "規劃請求被拒絕或逾時",
    "m.plan_interrupted": "規劃中斷：{detail}",
    "m.plan_timeout": "規劃逾時",
    "m.plan_failed": "規劃失敗：{code}",
    "m.plan_empty": "規劃結果為空",
    "m.not_ik_checked": "此姿態尚未通過 IK/碰撞檢查",
    "m.planned": "已規劃：{points} 點，{secs:.1f} s",
    "m.start_mismatch": "規劃起點與目前狀態不符（{joint} 差 {deg:.2f}°），請重新規劃",
    "m.motion_disabled": "execute_motion=false：拒絕執行（僅允許規劃/預覽）",
    "m.plan_expired": "預覽規劃已過期（{age:.0f} s > {max:.0f} s），請重新規劃",
    "m.exec_missing": "ExecuteTrajectory action 不存在",
    "m.exec_send_timeout": "執行請求逾時（已送出 stop）。" + NO_STOP_ZH,
    "m.exec_rejected": "執行請求被拒絕",
    "m.stop_no_ack": "已要求停止，但 move_group {secs:.0f} s 內未回應。" + NO_STOP_ZH,
    "m.exec_server_gone": "ExecuteTrajectory action server 已消失（move_group 可能已停止）。" + NO_STOP_ZH,
    "m.exec_timeout": "執行逾時（已送出 stop 與取消），請確認手臂狀態",
    "m.exec_failed": "執行失敗：{code}",
    "m.stopped_after_finish": "已停止（但軌跡在停止前已完成）",
    "m.exec_not_checked": "此姿態未通過 IK/碰撞檢查，拒絕執行",
    "m.no_plan": "此姿態尚無成功的規劃，請先規劃預覽",
    "m.goal_error": "到位誤差過大：{joint} {deg:.2f}°",
    "m.reached": "已到位（誤差 {deg:.3f}°）",
    "m.centre_path": "回中心路徑：{secs:.1f} s",
    "m.preview_centre_first": "請先預覽回中心路徑",
    "m.sample_disabled": "未啟用取樣（sample_mode=none）",
    "m.trigger_unset": "sample_mode=trigger 但未設定 trigger_service",
    "m.eh_missing": "找不到 easy_handeye2_msgs（未安裝或未 source）",
    "m.client_failed": "無法建立 client {name}：{detail}",
    "m.service_missing": "服務 {name} 不存在",
    "m.service_timeout": "服務 {name} 逾時",
    "m.eh_sampled": "已取樣（共 {n} 筆）",
    "m.tracking_unset": "未設定 tracking_base_frame / tracking_marker_frame",
    "m.marker_tf_missing": "TF {cam} -> {marker} 不存在：{detail}",
    "m.marker_too_few": "{window:.1f} s 內只收到 {n} 筆 {cam}->{marker} TF（標靶是否被偵測？）",
    "m.marker_stale": "最新 {cam}->{marker} TF 已 {age:.2f} s（> tf_max_age {max} s）",
    "m.marker_unstable": "標靶姿態不穩定：{n} 筆內最大偏差 {mm:.2f} mm / {deg:.3f}°（容許 {tmm} mm / {tdeg}°）",
    "m.no_det_status": "找不到該影像的偵測器狀態（detector_status_topic 是否正確？）",
    "m.det_quality": "偵測品質不足：{n} 個 marker，RMS {rms:.2f} px（{reason}）",
    "m.robot_tf_at_time": "無法取得影像時刻的 {base}->{eff} TF：{detail}",
    "m.sampled": "已取樣 #{n}（穩定度 {mm:.2f} mm / {deg:.3f}°）",
    "m.sampled_det": "已取樣 #{n}（穩定度 {mm:.2f} mm / {deg:.3f}°，{markers} 個 marker，RMS {rms:.2f} px）",
    "m.calib_degenerate": "旋轉多樣性不足：第二軸 RMS 旋轉 {deg:.2f}° < {min}°（旋轉幾乎都繞同一軸；請增加 rx/ry/rz 變化）",
    "m.calib_too_few": "至少需要 {min} 筆樣本（目前 {n} 筆）",
    "m.calib_failed": "無法計算：{detail}",
    "m.calib_done": "校正已計算（{n} 筆樣本）",
    "m.saved_samples": "已儲存 {n} 筆樣本到 {path}",
    "m.saved_samples_result": "已儲存 {n} 筆樣本與結果到 {path}",
    "m.load_mismatch": "檔案的 setup/frames（{setup}，{frames}）與目前設定不符",
    "m.loaded_samples": "已載入 {n} 筆樣本",
    "m.eh_server_hint": "服務 {name} 不存在（easy_handeye2 handeye_server 是否已啟動？）",
    "m.eh_invalid": "easy_handeye2 無法計算有效校正（{n} 筆樣本）",
    "m.eh_result": "校正完成（名稱 {name}，{type}，{n} 筆樣本）\n  平移 [m]：{tx:.4f}, {ty:.4f}, {tz:.4f}\n"
                   "  四元數 xyzw：{qx:.5f}, {qy:.5f}, {qz:.5f}, {qw:.5f}\n  RPY [°]：{r:.2f}, {p:.2f}, {y:.2f}",
    "m.eh_save_failed": "easy_handeye2 儲存失敗（是否已先計算校正？）",
    "m.eh_saved": "校正已儲存：{path}",
    "m.skipped_not_moved": "操作者略過（未移動）",
    "m.skipped_no_sample": "已到位，操作者略過取樣",
    "m.sample_failed": "取樣失敗：{why}",
    "m.joint_deg": "{joint} {value:+.1f}°",
    "m.joint_mm": "{joint} {value:+.1f} mm",
    "m.path_empty": "規劃的軌跡是空的",
    "m.path_joint_missing": "規劃的軌跡缺少關節 {joint} 的值",
    "m.path_nonfinite": "規劃的軌跡中關節 {joint} 有非有限值",
    "m.path_discontinuous": "規劃的軌跡在兩點之間跳動（{detail}）",
    "m.path_limit": "規劃的路徑超出關節極限：第 {point} 點 {joint} = {value:.1f}°（極限 [{lo:.1f}, {hi:.1f}]）",
    "m.path_limit_m": "規劃的路徑超出關節極限：第 {point} 點 {joint} = {value:.1f} mm（極限 [{lo:.1f}, {hi:.1f}]）",
    "m.path_goal_mismatch": "規劃的路徑沒有結束在目標（{detail}）",
    "m.path_excursion": "規劃的路徑讓 {joint} 超出起點/目標範圍 {value:.0f}°（上限 {thr:.0f}°）；請重新規劃或在手臂周圍留出空間",
    "m.path_excursion_m": "規劃的路徑讓 {joint} 超出起點/目標範圍 {value:.0f} mm（上限 {thr:.0f} mm）",
    "m.path_far_from_centre": "規劃的路徑離開中心組態的範圍（{desc}）",
    "m.move_too_long": "這次移動過長（{desc}）；請先回到中心",
    "m.centre_joints_mismatch": "記錄的中心組態與 group 的關節不符（缺少：{missing}；未知：{extra}）；請重新擷取中心",
    "m.joint_names_mismatch": "joint_names {given} 與 SRDF 中 group '{group}' 的關節 {srdf} 不同",
    "m.no_group_joints": "規劃 group 的關節未知，不允許任何移動",
    "m.start_mismatch_m": "規劃起點與目前狀態不符（{joint} 差 {mm:.2f} mm），請重新規劃",
    "m.goal_error_m": "到位誤差過大：{joint} {mm:.2f} mm",
    "m.cli_interrupted": "已中斷（{signal}）：已送出軟體停止；這不是安全停止",
    "m.limit_m": "{joint} = {value:.1f} mm 超出極限 [{lo:.1f}, {hi:.1f}]",
    "m.user_limit": "{joint} = {value:.1f}° 超出使用者範圍 [{lo:.1f}, {hi:.1f}]",
    "m.user_limit_m": "{joint} = {value:.1f} mm 超出使用者範圍 [{lo:.1f}, {hi:.1f}]",
    "m.path_user_limit": "規劃的路徑超出使用者範圍：第 {point} 點 {joint} = {value:.1f}°（範圍 [{lo:.1f}, {hi:.1f}]）",
    "m.path_user_limit_m": "規劃的路徑超出使用者範圍：第 {point} 點 {joint} = {value:.1f} mm（範圍 [{lo:.1f}, {hi:.1f}]）",
    "m.ik_choice": "最大關節變化 {deg:.0f}°；選用 {n} 個候選 IK 解中的第 {chosen} 個，加權成本 {cost:.3f}",
    "m.centre_outside_user_limit": "警告：目前的組態已經超出使用者範圍：{detail}",
    "m.user_ranges_unapplied": "無法套用 {joints} 的使用者關節範圍（{topic} 沒有 URDF，或 URDF 中沒有該關節）；拒絕檢查、規劃與執行",
    "m.limits_unknown": "關節型式與極限未知（{topic} 沒有 group 關節的 URDF）；拒絕執行",
    "m.cli_still_stopping": "再次收到 {signal}：仍在停止，等待 MoveIt 回報停止",
    "m.overrides_unapplied": "使用者範圍【未套用】（沒有 URDF 或關節不存在）：{ranges}；關節權重：{weights}",
    "m.overrides": "使用者範圍：{ranges}；關節權重：{weights}",
    "m.ik_none_valid": "{first}；其他 IK 解也不通過（{second}）",
    "r.setup.eye_on_base": "eye-on-base（相機固定，標靶在手臂上）",
    "r.setup.eye_in_hand": "eye-in-hand（相機在手臂上，標靶固定）",
    "r.transform.eye_on_base": "基座 -> 相機",
    "r.transform.eye_in_hand": "末端 -> 相機",
    "r.header": "{setup}，方法 {method}，{n} 筆樣本",
    "r.transform": "{name}：t [m] = {tx:.5f} {ty:.5f} {tz:.5f}；q xyzw = {qx:.6f} {qy:.6f} {qz:.6f} {qw:.6f}",
    "r.residual": "殘差：RMS {rms_mm:.2f} mm / {rms_deg:.3f}°，最大 {max_mm:.2f} mm / {max_deg:.3f}°，離群 {outliers}",
    "r.loo": "leave-one-out 分散：RMS {rms_mm:.2f} mm / {rms_deg:.3f}°，最大 {max_mm:.2f} mm / {max_deg:.3f}°",
    "r.diversity": "旋轉多樣性：第二軸 RMS {second:.1f}°，最大樣本對旋轉 {maxpair:.1f}°",
    "r.warning": "警告：{text}",
    "r.w.marginal_diversity": "旋轉多樣性勉強（第二軸 {deg:.1f}°）",
    "r.w.outliers": "離群樣本：{list}",
    "r.w.few_samples": "樣本少於 8 筆：leave-one-out 分散的參考價值有限",
    "r.verdict.good": "良好",
    "r.verdict.marginal": "勉強",
    "r.verdict.poor": "不佳",
    "r.verdict.line": "判定：{verdict}（{why}）",
    "r.verdict.why_ok": "殘差與 leave-one-out 都在「良好」門檻內",
    "r.verdict.why_resid": "殘差 RMS {mm:.2f} mm / {deg:.3f}°",
    "r.verdict.why_loo": "leave-one-out 最大 {mm:.2f} mm / {deg:.3f}°",
    "r.verdict.why_outliers": "{n} 筆離群樣本",
    "r.verdict.why_diversity": "旋轉多樣性勉強",
    "r.sample_line": "  樣本 {i:2d}：{mm:7.2f} mm {deg:7.3f}°{flag}",
    "r.loo_none": "leave-one-out 分散：未計算",
    "r.verdict.why_loo_none": "未計算 leave-one-out（樣本太少）",
    "r.verdict.why_loo_partial": "leave-one-out 有 {failed}/{total} 個子集無法求解",
    "r.verdict.why_few": "{n} 筆樣本；「良好」需要至少 {min} 筆",
    "m.calib_unreliable": "求解方法 '{method}' 在 OpenCV {version} 上不可靠；請改用：{available}",
    "r.outlier_flag": "  離群",
    "status.unchecked": "未檢查",
    "status.reachable": "可達",
    "status.unreachable": "不可達",
    "status.planned": "已規劃",
    "status.done": "完成",
    "status.failed": "失敗",
    "status.sample_failed": "取樣失敗",
    "status.skipped": "略過",
}

CATALOG = {"en": EN, "zh_TW": ZH}


def _fmt(template: str, params: Dict[str, Any], lang: str) -> str:
    p = {k: (render(v, lang) if isinstance(v, Msg) else v) for k, v in params.items()}
    try:
        return template.format(**p)
    except (KeyError, ValueError, IndexError):
        return template + " " + repr(p)


def render(msg, lang: str) -> str:
    if isinstance(msg, Msg):
        t = CATALOG.get(lang, EN).get(msg.key) or EN.get(msg.key) or msg.key
        return _fmt(t, msg.params, lang)
    return str(msg)


class Msg(str):
    """Translatable message. ``str(m)`` is the English text."""

    def __new__(cls, key: str, **params):
        if key not in EN:
            raise KeyError(f"unknown message key {key}")
        self = str.__new__(cls, _fmt(EN[key], params, "en"))
        self.key = key
        self.params = params
        return self

    def __reduce__(self):  # keep picklable
        return (_msg, (self.key, self.params))


def _msg(key, params):
    return Msg(key, **params)


def key_of(x) -> str:
    if isinstance(x, BaseException) and x.args:
        x = x.args[0]
    return getattr(x, "key", "")


def set_language(lang: str):
    global _lang
    if lang not in LANGS:
        raise ValueError(f"language must be one of {LANGS}")
    _lang = lang


def get_language() -> str:
    return _lang


def default_language(param: str = "") -> str:
    """``param`` if valid, else the system locale (zh_TW / zh_HK / zh_Hant -> zh_TW), else English."""
    if param in LANGS:
        return param
    loc = os.environ.get("LC_ALL") or os.environ.get("LC_MESSAGES") or os.environ.get("LANG") or ""
    if not loc:
        try:
            loc = locale.getlocale()[0] or ""
        except ValueError:
            loc = ""
    loc = loc.replace("-", "_")
    if loc.startswith(("zh_TW", "zh_HK", "zh_Hant", "zh_MO")):
        return "zh_TW"
    return "en"


def tr(key: str, **params) -> str:
    """Translate a catalogue key in the current language."""
    t = CATALOG[_lang].get(key) or EN.get(key)
    if t is None:
        raise KeyError(f"unknown message key {key}")
    return _fmt(t, params, _lang)


def tr_msg(x) -> str:
    """Render a Msg / exception carrying a Msg / plain string in the current language."""
    if isinstance(x, BaseException):
        x = x.args[0] if x.args else str(x)
    return render(x, _lang)


def register(en: Dict[str, str], zh: Dict[str, str]):
    """Add GUI strings (kept in gui_text.py) to the catalogue."""
    EN.update(en)
    ZH.update(zh)
