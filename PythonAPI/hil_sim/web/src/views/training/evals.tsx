// AI training > Drone navigation: the nav brain's evaluation history (GET /rl/nav/evals,
// data_reports.nav_evals): every route / detour / corner-margin check and the CARLA-trip
// failure analyses, read from rl_delivery/ each time a file changes. Nothing hard-coded.
// AI 学習 > ドローン航法：評価の履歴（経路・迂回・角の余白の確認、CARLA 試行の失敗解析）。
import { useMemo } from 'react'
import { useLang, useT } from '@/lib/i18n'
import { usePoll } from '@/lib/poll'
import { fmt } from '@/lib/fmt'
import { cn } from '@/lib/utils'
import { Badge, Card, EmptyState } from '@/components/ui'

type Counts = Record<string, number>
interface Check {
  file: string; mtime: number | null; checkpoint: string; steps: number | null; route: boolean | null
  route_margin: number | null; seeded: boolean | null; wind: string; sets: Record<string, Counts | null>
}
interface Analysis {
  file: string; mtime: number | null; checkpoint: string; steps: number | null; wind: number | null
  kind: 'carla' | 'practice'; dropfix: boolean; counts: Counts; causes: Counts; trips: number
}
interface Reply {
  checks: Check[]; analyses: Analysis[]; latest: string | null; latest_steps: number | null
  latest_margin: number | null; notes: string[]; updated: number | null; as_of: number; error?: string
}

export const mSteps = (n: number | null | undefined) => (n == null ? '–' : `${fmt(n / 1e6, 1)} M`)
export function asOf(t: number | null | undefined, lang: string): string {
  return t ? new Date(t * 1000).toLocaleString(lang === 'ja' ? 'ja-JP' : 'en-GB') : '–'
}

const SETS: [string, string, number][] = [
  ['detour_32', 'ev_set_cross', 32], ['normal_32', 'ev_set_normal', 32],
  ['carla_trips_30', 'ev_set_carla', 30], ['carla_trips_30_opensky', 'ev_set_open', 30],
]

/** "completed (no-fly)" of one trip set; tone by completion. / 完了数（飛行禁止） */
function SetCell({ c, of }: { c: Counts | null | undefined; of: number }) {
  if (!c) return <td className="px-2 py-1.5 text-right text-fg-mute">–</td>
  const done = c.completed ?? 0, nf = c.crash_nofly ?? 0
  const share = done / of
  return (
    <td className={cn('num px-2 py-1.5 text-right', share >= 0.8 ? 'text-accent' : share < 0.5 ? 'text-warn' : 'text-fg')}
      title={Object.entries(c).map(([k, v]) => `${k} ${v}`).join(', ')}>
      {done}<span className="text-fg-mute">/{of}</span>{nf > 0 && <span className="ml-1 text-xs text-danger">({nf})</span>}
    </td>
  )
}

export default function NavEvals() {
  const t = useT()
  const { lang } = useLang()
  const { data, error } = usePoll<Reply>('/rl/nav/evals', 30000)
  const checks = useMemo(() => [...(data?.checks ?? [])].reverse(), [data])
  const latest = data?.latest_steps ?? null
  const windLabel = (w: string) => (w === 'mixed' ? t('ev_wind_mixed') : Number(w) === 0 ? t('ev_wind_calm') : `${fmt(Number(w) * 100, 0)} %`)
  const th = 'px-2 py-2 font-medium whitespace-nowrap'
  return (
    <Card title={t('ev_title')} className="xl:col-span-4"
      actions={data?.latest ? <Badge tone="accent">{t('ev_latest', { s: mSteps(latest), m: data.latest_margin != null ? fmt(data.latest_margin, 0) : '–' })}</Badge> : null}
      footer={<>{t('ev_foot')} {t('tr_asof', { t: asOf(data?.updated, lang) })}{data?.notes.length ? ` ${t('ev_notes')}: ${data.notes.join(', ')}` : ''}</>}>
      {data === null ? <EmptyState>{error ? t('ev_error') : '…'}</EmptyState>
        : data.error ? <EmptyState>{t('ev_error')}: {data.error}</EmptyState>
        : checks.length === 0 ? <EmptyState>{t('ev_none')}</EmptyState> : (
          <div className="-mx-4 overflow-x-auto px-4">
            <table className="w-full min-w-[860px] border-collapse text-sm">
              <thead>
                <tr className="border-b border-line text-xs text-fg-mute">
                  <th scope="col" className={cn(th, 'text-left')}>{t('ev_th_ck')}</th>
                  <th scope="col" className={cn(th, 'text-right')}>{t('ev_th_margin')}</th>
                  <th scope="col" className={cn(th, 'text-left')}>{t('ev_th_wind')}</th>
                  {SETS.map(([k, lab]) => <th key={k} scope="col" className={cn(th, 'text-right')}>{t(lab)}</th>)}
                  <th scope="col" className={cn(th, 'text-left')}>{t('ev_th_src')}</th>
                </tr>
              </thead>
              <tbody>
                {checks.map((c, i) => (
                  <tr key={`${c.file}|${c.checkpoint}|${c.wind}|${i}`} className={cn('border-b border-line/50 hover:bg-card-2/60', c.steps === latest && c.route_margin === data.latest_margin && 'bg-accent/5')}>
                    <td className="num px-2 py-1.5 whitespace-nowrap">{mSteps(c.steps)}
                      {c.steps === latest && <Badge tone="accent" className="ml-2">{t('ev_is_latest')}</Badge>}</td>
                    <td className="num px-2 py-1.5 text-right">{c.route_margin != null ? `${fmt(c.route_margin, 0)} m` : <span className="text-fg-mute" title={t('ev_nomargin')}>–</span>}</td>
                    <td className="px-2 py-1.5 text-xs whitespace-nowrap">{windLabel(c.wind)}</td>
                    {SETS.map(([k, , of]) => <SetCell key={k} c={c.sets[k]} of={of} />)}
                    <td className="px-2 py-1.5 text-xs text-fg-mute whitespace-nowrap" title={c.file}>{c.file.split('/').pop()} · {asOf(c.mtime, lang)}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
        )}
      {data && data.analyses.length > 0 && <>
        <h4 className="mt-2 text-[11px] font-semibold uppercase tracking-[0.12em] text-fg-mute">{t('ev_an_title')}</h4>
        <div className="-mx-4 overflow-x-auto px-4">
          <table className="w-full min-w-[760px] border-collapse text-sm">
            <thead>
              <tr className="border-b border-line text-xs text-fg-mute">
                {['ev_an_what', 'ev_th_ck', 'ev_th_wind', 'ev_an_done', 'ev_an_nofly', 'ev_an_obst', 'ev_an_causes'].map((k, i) =>
                  <th key={k} scope="col" className={cn(th, i >= 3 && i <= 5 ? 'text-right' : 'text-left')}>{t(k)}</th>)}
              </tr>
            </thead>
            <tbody>
              {data.analyses.map((a) => (
                <tr key={a.file} className="border-b border-line/50 hover:bg-card-2/60">
                  <td className="px-2 py-1.5" title={a.file}>{t(a.kind === 'practice' ? 'ev_an_practice' : 'ev_an_carla')}
                    {a.dropfix && <Badge tone="good" className="ml-2">{t('ev_an_fix')}</Badge>}</td>
                  <td className="num px-2 py-1.5">{mSteps(a.steps)}</td>
                  <td className="px-2 py-1.5 text-xs">{a.wind == null ? '–' : a.wind === 0 ? t('ev_wind_calm') : `${fmt(a.wind * 100, 0)} %`}</td>
                  <td className="num px-2 py-1.5 text-right">{a.counts.completed ?? 0}<span className="text-fg-mute">/{a.trips}</span></td>
                  <td className="num px-2 py-1.5 text-right">{a.counts.crash_nofly ?? 0}</td>
                  <td className="num px-2 py-1.5 text-right">{a.counts.crash_obstacle ?? 0}</td>
                  <td className="px-2 py-1.5 font-mono text-xs text-fg-2">{Object.entries(a.causes).sort((x, y) => y[1] - x[1]).map(([k, v]) => `${k} ${v}`).join(' · ') || '–'}</td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      </>}
    </Card>
  )
}
