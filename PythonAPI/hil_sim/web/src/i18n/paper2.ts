// The Paper 2 results page (/paper2): EN / JA. Chart text stays English.
// Paper 2 結果ページの文言（図中の文字は英語のみ）
import { registerDict } from '@/lib/i18n'

registerDict(
  {
    p2r_title: 'Paper 2 results (preliminary)',
    p2r_sub: 'Sidewalk porter bots of the LMH-3 hub: the pure-RL driving brain (finds its own way from the goal alone, door drop, lobby, return and reverse into its bay) against the rule baseline. The matched B baselines come later. Read from the local research folder; nothing leaves this computer.',
    p2r_back: 'Dashboard', p2r_updated: 'updated {t}', p2r_loading: 'Loading the results…', p2r_error: 'Could not read the results: {e}',
    p2r_open: 'Paper 2 results ↗', p2r_open_title: 'Open the Paper 2 (porter bots) results in a new tab',
    p2r_h_success: 'Latest test success', p2r_h_rule: 'Rule baseline, same trips', p2r_h_dist: 'Curriculum trip length', p2r_h_steps: 'Training steps',
    p2r_training: 'training', p2r_idle: 'not training',
    p2r_s_curve: 'Learning curve', p2r_s_curve_n: 'Fixed test trips every 100 000 steps at the current curriculum length (a third door drop, lobby, return + dock). The rule baseline uses the walking-distance map the brain never sees.',
    p2r_curve_measure: 'Measure', p2r_c_success: 'Success %', p2r_c_jobs: 'Success by job %', p2r_c_safety: 'Safety (hits %, road s, red s)', p2r_c_dist: 'Trip length (m)',
    p2r_s_eval: 'Evaluation: brain vs rule by trip length', p2r_s_eval_n: 'Same fixed trips (seeds 9000+) for both, {n} per length. Bars = success over all jobs.',
    p2r_eval_pick: 'Evaluation', p2r_job: 'Job', p2r_j_all: 'All jobs', p2r_j_door: 'Door drop', p2r_j_lobby: 'Lobby', p2r_j_return: 'Return + dock',
    p2r_s_sheet: 'Data sheet (paper2_results.csv)', p2r_s_sheet_n: 'One row per evaluation, method, trip length and job: {f}',
    p2r_s_checks: 'Training checks (every 30 minutes)', p2r_s_checks_n: 'What was seen and changed at each check (results/porter_checks.md).',
    p2r_none_eval: 'No evaluation yet: run `python -m rl_delivery.paper2_report --eval`.', p2r_none_curve: 'No training progress yet.', p2r_none_checks: 'No checks logged yet.',
    p2r_col_time: 'Time', p2r_col_steps: 'Steps', p2r_col_dist: 'Dist m', p2r_col_success: 'Success', p2r_col_rule: 'Rule', p2r_col_note: 'Note',
    p2r_col_method: 'Method', p2r_col_job: 'Job', p2r_col_trips: 'Trips', p2r_col_hit: 'Hit person', p2r_col_stuck: 'Stuck', p2r_col_timeout: 'Timeout',
    p2r_col_road: 'Road s', p2r_col_red: 'Red s', p2r_col_bumps: 'Bumps', p2r_col_ttime: 'Trip s',
    p2r_m_rl: 'Porter RL', p2r_m_rule: 'Rule baseline',
  },
  {
    p2r_title: 'Paper 2 結果（暫定）',
    p2r_sub: 'LMH-3 ハブの歩道ポーター：純粋 RL の走行ブレイン（目標だけで自分で経路を探す・玄関前・ロビー・帰還してベイに後退入庫）とルール基準の比較。B 基準は後日。ローカルの研究フォルダから読み込み、外部には送信しません。',
    p2r_back: 'ダッシュボード', p2r_updated: '更新 {t}', p2r_loading: '結果を読み込み中…', p2r_error: '結果を読めませんでした：{e}',
    p2r_open: 'Paper 2 結果 ↗', p2r_open_title: 'Paper 2（ポーター）の結果を新しいタブで開く',
    p2r_h_success: '最新の試験成功率', p2r_h_rule: 'ルール基準（同じ試験）', p2r_h_dist: 'カリキュラムの距離', p2r_h_steps: '学習ステップ',
    p2r_training: '学習中', p2r_idle: '停止中',
    p2r_s_curve: '学習曲線', p2r_s_curve_n: '10 万ステップごとに現在の距離で固定の試験（玄関前・ロビー・帰還＋入庫を 1/3 ずつ）。ルール基準はブレインが見ない距離マップを使う。',
    p2r_curve_measure: '指標', p2r_c_success: '成功率 %', p2r_c_jobs: '仕事別の成功率 %', p2r_c_safety: '安全（接触 %・車道 s・赤信号 s）', p2r_c_dist: '距離（m）',
    p2r_s_eval: '評価：距離ごとのブレインと基準', p2r_s_eval_n: '両者に同じ固定の試験（シード 9000〜）、距離ごとに {n} 回。棒 = 全仕事の成功率。',
    p2r_eval_pick: '評価', p2r_job: '仕事', p2r_j_all: '全仕事', p2r_j_door: '玄関前', p2r_j_lobby: 'ロビー', p2r_j_return: '帰還＋入庫',
    p2r_s_sheet: '結果シート（paper2_results.csv）', p2r_s_sheet_n: '評価・手法・距離・仕事ごとに 1 行：{f}',
    p2r_s_checks: '学習の確認（30 分ごと）', p2r_s_checks_n: '各確認で見たことと変更（results/porter_checks.md）。',
    p2r_none_eval: '評価がまだありません：`python -m rl_delivery.paper2_report --eval` を実行。', p2r_none_curve: '学習の進捗はまだありません。', p2r_none_checks: '確認の記録はまだありません。',
    p2r_col_time: '時刻', p2r_col_steps: 'ステップ', p2r_col_dist: '距離 m', p2r_col_success: '成功', p2r_col_rule: '基準', p2r_col_note: 'メモ',
    p2r_col_method: '手法', p2r_col_job: '仕事', p2r_col_trips: '回数', p2r_col_hit: '接触', p2r_col_stuck: '立往生', p2r_col_timeout: '時間切れ',
    p2r_col_road: '車道 s', p2r_col_red: '赤信号 s', p2r_col_bumps: '衝突', p2r_col_ttime: '時間 s',
    p2r_m_rl: 'ポーター RL', p2r_m_rule: 'ルール基準',
  },
)
