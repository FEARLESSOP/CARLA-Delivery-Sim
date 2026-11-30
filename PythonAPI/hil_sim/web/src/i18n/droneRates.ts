import { registerDict } from '@/lib/i18n'

// Settings > Drone rates (free-roam FPV drone, play_drone.py; drone_rates.py).
// Parameter labels and help come from /api/drone_rates (EN + JA); these are
// the page's own strings.
// 設定 > ドローンのレート（ドローン自由飛行）の文言
registerDict({
  set_drone: 'Drone rates',
  dr_wait: 'Waiting for the drone rates…',
  dr_card_presets: 'Presets', dr_card_curve: 'Rate curves (ACRO)',
  dr_intro: 'How the free-roam FPV drone answers the sticks. Changes reach the drone within about a second while you fly (no restart); the drone window shows “rates: <preset>”. Saved in drone_rates.json.',
  dr_builtin: 'Built-in', dr_user: 'Your presets', dr_custom: 'custom (edited)',
  dr_active: 'Active', dr_max: 'max {v}°/s',
  dr_save_ph: 'name for your preset', dr_save: 'Save as custom', dr_saved: 'Saved as',
  dr_name_need: 'Type a name first.', dr_replace_sure: 'Replace “{p}”?', dr_deleted: 'Deleted',
  dr_del_q: 'Delete preset', dr_del_sure: 'Delete “{p}”?',
  dr_reset: 'Reset to default', dr_reset_sure: 'Click again to reset', dr_reset_done: 'Back to the Betaflight defaults.',
  dr_save_h: 'Save the current values under a name; it then appears with the presets.',
  dr_curve_h: 'Rotation rate (deg/s) against stick deflection, Betaflight formula: 200 × RC rate × stick (with expo) ÷ (1 − super rate × |stick|). Dashed: the Betaflight default.',
  dr_curve_aria: 'Rate curves: roll {r}, pitch {p}, yaw {y} degrees per second at full stick',
  dr_stick: 'stick', dr_default_curve: 'Betaflight default',
  dr_rc: 'RC rate', dr_super: 'Super rate', dr_expo: 'Expo',
  dr_axis_h: 'Full stick: {v}°/s', dr_number: 'value',
  dr_roll: 'Roll', dr_pitch: 'Pitch', dr_yaw: 'Yaw',
  dr_modes_h: 'ACRO 3D: no self-levelling, centred left stick = zero thrust. ANGLE: self-levelling like a DJI drone (LB switches the mode).',
}, {
  set_drone: 'ドローンのレート',
  dr_wait: 'ドローンのレート設定を待機中…',
  dr_card_presets: 'プリセット', dr_card_curve: 'レートカーブ（ACRO）',
  dr_intro: 'FPV ドローン（自由飛行）のスティックへの反応。変更は飛行中でも約 1 秒で反映されます（再起動不要）。ドローン画面に「rates: <プリセット>」と表示。drone_rates.json に保存。',
  dr_builtin: '組み込み', dr_user: '自分のプリセット', dr_custom: 'カスタム（変更あり）',
  dr_active: '使用中', dr_max: '最大 {v}°/s',
  dr_save_ph: 'プリセット名', dr_save: 'カスタムとして保存', dr_saved: '保存しました:',
  dr_name_need: '名前を入力してください。', dr_replace_sure: '「{p}」を上書き？', dr_deleted: '削除しました',
  dr_del_q: 'プリセットを削除', dr_del_sure: '「{p}」を削除？',
  dr_reset: '既定値に戻す', dr_reset_sure: 'もう一度クリックで戻す', dr_reset_done: 'Betaflight 既定値に戻しました。',
  dr_save_h: '現在の値に名前を付けて保存すると、プリセットと並んで表示されます。',
  dr_curve_h: 'スティック量に対する回転速度（°/s）。Betaflight の式：200 × RC レート × スティック（エクスポ適用）÷（1 − スーパーレート × |スティック|）。破線は Betaflight 既定値。',
  dr_curve_aria: 'レートカーブ：スティック最大でロール {r}、ピッチ {p}、ヨー {y} °/s',
  dr_stick: 'スティック', dr_default_curve: 'Betaflight 既定',
  dr_rc: 'RC レート', dr_super: 'スーパーレート', dr_expo: 'エクスポ',
  dr_axis_h: 'スティック最大：{v}°/s', dr_number: '値',
  dr_roll: 'ロール', dr_pitch: 'ピッチ', dr_yaw: 'ヨー',
  dr_modes_h: 'ACRO 3D：自動水平なし、左スティック中央で推力 0。ANGLE：DJI 風の自動水平（LB でモード切替）。',
})
