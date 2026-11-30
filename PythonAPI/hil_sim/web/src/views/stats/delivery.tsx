// Statistics > Delivery runs: every run in data/delivery/<stamp>/ (GET /delivery/sessions,
// dashboard.py + data_reports.py). Complete runs come from summary.json; live or killed
// runs from events.csv. Mode: automatic, manual delivery (the player drove a pod) or a
// Paper 1 CARLA test (seed + arm, the same runs as the Paper 1 page's CARLA table).
// 統計 > 配送ラン：data/delivery の全ラン（完了は summary.json、実行中・中断は events.csv から）。
import { useMemo, useState } from 'react'
import { useT } from '@/lib/i18n'
import { usePoll } from '@/lib/poll'
import { fmt, fmtDur } from '@/lib/fmt'
import { cn } from '@/lib/utils'
import { Badge, Button, Card, EmptyState, Segmented, type Tone } from '@/components/ui'

interface Run {
  stamp: string; start: string; map: string | null; vans: number | null; seed: number | null
  status: 'complete' | 'live' | 'incomplete'; mode: 'auto' | 'player' | 'paper1'
  paper1: { seed: number | null; arm: 'B4' | 'rule'; file: string } | null
  sim_s: number; delivered: number; delivered_drone: number; delivered_pod: number; per_h: number | null
  failed: number; crashes: number; mean_wait_s: number | null; stranded: number; updated: number
}
interface Reply { runs: Run[]; as_of: number; updated: number | null; error?: string }

const STATUS_TONE: Record<Run['status'], Tone> = { complete: 'neutral', live: 'good', incomplete: 'warn' }
const MODE_TONE: Record<Run['mode'], Tone> = { auto: 'neutral', player: 'accent', paper1: 'info' }
type Filter = 'all' | Run['mode']
const PAGE = 40

export function asOf(t: number | null | undefined, lang: string): string {
  return t ? new Date(t * 1000).toLocaleString(lang === 'ja' ? 'ja-JP' : 'en-GB') : '–'
}

export default function DeliveryRuns({ lang }: { lang: string }) {
  const t = useT()
  const { data, error } = usePoll<Reply>('/delivery/sessions', 10000)
  const [filter, setFilter] = useState<Filter>('all')
  const [shown, setShown] = useState(PAGE)
  const all = useMemo(() => data?.runs ?? [], [data])
  // runs shorter than a minute with nothing delivered are start-up attempts / 1 分未満で配達 0 は起動の試行
  const [hideShort, setHideShort] = useState(true)
  const rows = useMemo(() => all.filter((r) => (filter === 'all' || r.mode === filter)
    && (!hideShort || r.status === 'live' || r.sim_s >= 60 || r.delivered > 0)), [all, filter, hideShort])
  const tot = rows.reduce((a, r) => ({ d: a.d + r.delivered, dr: a.dr + r.delivered_drone, s: a.s + r.sim_s, c: a.c + r.crashes }),
    { d: 0, dr: 0, s: 0, c: 0 })
  const cell = 'px-2 py-1.5'
  const modeLabel = (r: Run) => r.mode === 'paper1' && r.paper1
    ? t('dr_mode_p1', { s: r.paper1.seed ?? '?', a: r.paper1.arm === 'B4' ? 'B4' : t('dr_rule') }) : t(`dr_mode_${r.mode}`)
  return (
    <Card title={t('dr_title')} footer={t('dr_foot', { t: asOf(data?.as_of, lang) })}>
      <div className="flex flex-wrap items-center justify-between gap-3">
        <div className="flex flex-wrap items-center gap-3">
          <Segmented size="sm" label={t('st_kind')} value={filter} onChange={(v) => { setFilter(v); setShown(PAGE) }}
            options={[{ value: 'all', label: t('st_kind_all') }, { value: 'auto', label: t('dr_mode_auto') },
              { value: 'player', label: t('dr_mode_player') }, { value: 'paper1', label: t('dr_mode_paper1') }]} />
          <Button size="sm" onClick={() => setHideShort((v) => !v)} aria-pressed={hideShort}>
            {hideShort ? t('dr_show_short') : t('dr_hide_short')}</Button>
        </div>
        {rows.length > 0 && (
          <dl className="flex flex-wrap gap-x-5 gap-y-1 text-xs">
            <div className="text-fg-mute">{t('dr_count', { n: rows.length })}</div>
            <div><dt className="inline text-fg-mute">{t('dr_tot_deliv')} </dt><dd className="num inline text-fg">{tot.d} ({t('dr_drone')} {tot.dr})</dd></div>
            <div><dt className="inline text-fg-mute">{t('dr_tot_time')} </dt><dd className="num inline text-fg">{fmtDur(tot.s)}</dd></div>
            <div><dt className="inline text-fg-mute">{t('st_total_crash')} </dt><dd className="num inline text-fg">{tot.c}</dd></div>
          </dl>
        )}
      </div>
      {data === null ? <EmptyState>{error ? t('dr_error') : t('st_loading')}</EmptyState>
        : data.error ? <EmptyState>{t('dr_error')}: {data.error}</EmptyState>
        : rows.length === 0 ? <EmptyState>{t('dr_empty')}</EmptyState> : (
          <div className="-mx-4 overflow-x-auto px-4">
            <table className="w-full min-w-[860px] border-collapse text-sm">
              <thead>
                <tr className="border-b border-line text-xs text-fg-mute">
                  {['dr_th_start', 'th_map', 'dr_th_mode', 'dr_th_sim', 'dr_th_deliv', 'dr_th_perh', 'dr_th_failed', 'th_crash', 'dr_th_wait', 'dr_th_status'].map((k, i) =>
                    <th key={k} scope="col" className={cn('px-2 py-2 font-medium whitespace-nowrap', i > 2 && i < 9 ? 'text-right' : 'text-left')}>{t(k)}</th>)}
                </tr>
              </thead>
              <tbody>
                {rows.slice(0, shown).map((r) => (
                  <tr key={r.stamp} className={cn('border-b border-line/50 hover:bg-card-2/60', r.status === 'live' && 'bg-accent/5')}>
                    <td className={cn(cell, 'num whitespace-nowrap')} title={r.stamp}>{r.start.replace('T', ' ')}</td>
                    <td className={cell}>{r.map ?? '–'}{r.vans != null && <span className="ml-1 text-xs text-fg-mute">· {t('dr_pods', { n: r.vans })}</span>}</td>
                    <td className={cell}><Badge tone={MODE_TONE[r.mode]} title={r.paper1?.file}>{modeLabel(r)}</Badge></td>
                    <td className={cn(cell, 'num text-right')}>{fmtDur(r.sim_s)}</td>
                    <td className={cn(cell, 'num text-right')} title={t('dr_split_h')}>{r.delivered} <span className="text-xs text-fg-mute">({r.delivered_pod} / {r.delivered_drone})</span></td>
                    <td className={cn(cell, 'num text-right')}>{r.per_h == null ? '–' : fmt(r.per_h, 1)}</td>
                    <td className={cn(cell, 'num text-right', r.failed > 0 && 'text-warn')}>{r.failed}</td>
                    <td className={cn(cell, 'num text-right', r.crashes > 0 && 'font-semibold text-danger')}>{r.crashes}</td>
                    <td className={cn(cell, 'num text-right')}>{r.mean_wait_s == null ? '–' : `${fmt(r.mean_wait_s, 0)} s`}</td>
                    <td className={cell}><Badge tone={STATUS_TONE[r.status]} dot={r.status === 'live'}>{t(`dr_st_${r.status}`)}</Badge></td>
                  </tr>
                ))}
              </tbody>
            </table>
            {rows.length > shown && (
              <div className="mt-3 flex justify-center">
                <Button size="sm" onClick={() => setShown((n) => n + PAGE)}>{t('st_more', { n: Math.min(PAGE, rows.length - shown) })}</Button>
              </div>
            )}
          </div>
        )}
    </Card>
  )
}
