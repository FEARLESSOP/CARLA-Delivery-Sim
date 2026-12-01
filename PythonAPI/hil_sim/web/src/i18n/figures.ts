// Publication-figure gallery on the results pages: EN / JA (the figures themselves come in both languages).
// 結果ページの論文用図ギャラリーの文言（図そのものも英語版と日本語版がある）
import { registerDict } from '@/lib/i18n'

registerDict(
  {
    fg_title: 'Analysis figures', fg_file: 'Figure file', fg_file_title: 'Open the publication figure (PNG / EPS, English and Japanese)', fg_newtab: 'Open in a new tab', fg_rebuild: 'Rebuild from the latest results', fg_building: 'Building the figures…',
    fg_zip: 'Download all (EN + JA, PNG + EPS, zip)', fg_generated: 'made {t}',
    fg_formats: 'Every figure in English and Japanese, each as PNG (300 dpi) and EPS with editable text, made by Python (rl_delivery/figures.py); a rebuild takes about 4 minutes.',
    fg_method: 'Statistics:', fg_none: 'No figures yet: press "Rebuild from the latest results".',
    fg_source: 'data:', fg_zoom: 'Show larger', fg_close: 'Close', fg_skipped: '{n}: not drawn ({w})',
    fg_section_note: 'Interactive charts (point at any mark for its numbers, click a legend entry to hide it) in the style of current RL reporting: confidence intervals, interquartile means, performance profiles, paired differences. "Figure file" opens the paper-ready figure (PNG / EPS, English and Japanese).',
  },
  {
    fg_title: '分析図', fg_file: '図ファイル', fg_file_title: '論文用の図を開く（PNG・EPS、英語・日本語）', fg_newtab: '新しいタブで開く', fg_rebuild: '最新の結果で作り直す', fg_building: '図を作成中…',
    fg_zip: 'すべて保存（英語＋日本語、PNG＋EPS、zip）', fg_generated: '作成 {t}',
    fg_formats: '全ての図を英語版と日本語版で、それぞれ PNG（300 dpi）と文字を編集できる EPS で作成（Python、rl_delivery/figures.py）。作り直しは約 4 分。',
    fg_method: '統計：', fg_none: '図はまだありません。「最新の結果で作り直す」を押してください。',
    fg_source: 'データ：', fg_zoom: '拡大表示', fg_close: '閉じる', fg_skipped: '{n}：作成せず（{w}）',
    fg_section_note: '対話的な図（印に触れると数値、凡例のクリックで非表示）。最近の強化学習の報告方式：信頼区間・四分位平均・性能プロファイル・対応のある差。「図ファイル」で論文用の図（PNG・EPS、英語・日本語）を開く。',
  },
)
