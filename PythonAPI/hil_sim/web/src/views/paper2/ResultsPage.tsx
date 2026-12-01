// Paper 2 results page (/paper2, opened in a new tab from the dashboard): the porter bots'
// driving brain vs the rule baseline, preliminary (the B baselines come later). Every number
// comes from /rl/paper2/data (rl_delivery/paper2_report.py, local files only).
// Paper 2 結果ページ（暫定）。数値は全てローカルのファイルから。
import { useEffect, useMemo, useState } from 'react'
import '@/i18n/paper2'
import { useLang, useT } from '@/lib/i18n'
import { C } from '@/lib/colors'
import { Badge, EmptyState, Segmented, Select } from '@/components/ui'
import Aurora from '@/components/bits/Aurora'
import CountUp from '@/components/bits/CountUp'
import GradientText from '@/components/bits/GradientText'
import SpotlightCard from '@/components/bits/SpotlightCard'
import { Bars, LineChart, fmtN, type LineSeries } from '../paper1/charts'
import '@/i18n/figures'
import FigureGallery from '@/views/figures/FigureGallery'

type Val = number | string | null
interface Prog { steps: number; dist: number; success: number; door: number; lobby: number; return: number; hit_pedestrian: number; road_s: number; red_s: number; rule_success: number; [k: string]: Val }
interface SheetRow { eval: string; time: string; map: string; method: string; checkpoint: string; steps: Val; dist_m: number; job: string; trips: number; success: number; hit_pedestrian: number; stuck: number; timeout: number; road_s: number; red_s: number; bumps: number; time_s: number; [k: string]: Val }
interface Check { time: string; steps: string; dist: string; success: string; rule: string; note: string }
interface Data { progress: Prog[]; sheet: SheetRow[]; evals: string[]; latest_eval: string | null; checks: Check[]
  state: { dist?: number; steps?: number; map?: string }; training_alive: boolean; dists: number[]; sheet_file: string; updated: number; error?: string }

const JOBS = ['all', 'door', 'lobby', 'return']
const JCOL: Record<string, string> = { door: C.cyan, lobby: C.violet, return: C.s1 }
const pct = (v: Val) => (typeof v === 'number' ? v * 100 : 0)

function Section({ title, note, children }: { title: string; note?: string; children: React.ReactNode }) {
  return (
    <section className="flex flex-col gap-3 rounded-[var(--radius-card)] border border-line bg-card p-4 shadow-[var(--shadow-card)] md:p-5">
      <div>
        <h2 className="text-base font-semibold text-fg md:text-lg" style={{ textWrap: 'balance' }}>{title}</h2>
        {note && <p className="mt-1 max-w-[80ch] text-xs leading-relaxed text-fg-mute">{note}</p>}
      </div>
      {children}
    </section>
  )
}

function Big({ label, value, digits, unit, tone }: { label: string; value: number | null; digits: number; unit: string; tone?: string }) {
  return (
    <SpotlightCard className="!rounded-[var(--radius-card)] border border-line !bg-card p-4" spotlightColor="rgba(34, 197, 94, 0.18)">
      <div className="text-[11px] font-semibold uppercase tracking-[0.12em] text-fg-mute">{label}</div>
      <div className="mt-1 flex items-baseline gap-1.5">
        <span className="num text-3xl font-semibold" style={{ color: tone ?? C.fg }}>{value == null ? '–' : <CountUp to={value} decimals={digits} duration={1.2} />}</span>
        <span className="text-sm text-fg-2">{unit}</span>
      </div>
    </SpotlightCard>
  )
}

export default function ResultsPage() {
  const t = useT()
  const { lang, setLang } = useLang()
  const [data, setData] = useState<Data | null>(null)
  const [err, setErr] = useState<string | null>(null)
  // publication figures first (2026-11-30 redesign), the interactive explorer second / 論文用の図を先頭に
  const [view, setView] = useState<'figures' | 'explore'>(() => (window.location.hash === '#explore' ? 'explore' : 'figures'))
  const chooseView = (v: string) => { setView(v as 'figures' | 'explore'); window.location.hash = v === 'figures' ? '' : v }
  const [curve, setCurve] = useState('success')
  const [ev, setEv] = useState<string>('')
  const [job, setJob] = useState('all')

  useEffect(() => {
    const load = () => fetch('/rl/paper2/data', { cache: 'no-cache' }).then((r) => r.json()).then((d: Data) => {
      if (d.error) setErr(d.error); else { setData(d); setErr(null) }
    }).catch((e) => setErr(String(e)))
    load()
    const id = window.setInterval(load, 60000)                 // training runs: refresh every minute / 毎分更新
    return () => window.clearInterval(id)
  }, [])
  useEffect(() => { document.title = t('p2r_title') }, [t])
  const evName = ev || data?.latest_eval || ''
  const evRows = useMemo(() => (data?.sheet ?? []).filter((r) => r.eval === evName), [data, evName])

  if (err) return <div className="p-6 text-danger">{t('p2r_error', { e: err })}</div>
  if (!data) return <div className="p-6 text-fg-mute">{t('p2r_loading')}</div>

  const prog = data.progress.filter((p) => typeof p.steps === 'number')
  const last = prog.length ? prog[prog.length - 1] : null
  const mk = (key: string, label: string, color: string, f: (p: Prog) => number, dash = false): LineSeries =>
    ({ key, label, color, dash, points: prog.map((p) => ({ x: p.steps, y: f(p) })) })
  const series: LineSeries[] = curve === 'success' ? [mk('s', 'Porter RL', C.accent, (p) => pct(p.success)), mk('r', 'Rule baseline', C.fg2, (p) => pct(p.rule_success), true)]
    : curve === 'jobs' ? [mk('d', 'Door drop', JCOL.door, (p) => pct(p.door)), mk('l', 'Lobby', JCOL.lobby, (p) => pct(p.lobby)), mk('b', 'Return + dock', JCOL.return, (p) => pct(p.return))]
    : curve === 'safety' ? [mk('h', 'Hit a person %', C.danger, (p) => pct(p.hit_pedestrian)), mk('rd', 'On the road s', C.warn, (p) => Number(p.road_s ?? 0)), mk('rs', 'Red crossing s', C.violet, (p) => Number(p.red_s ?? 0))]
    : [mk('dist', 'Trip length', C.info, (p) => Number(p.dist ?? 0))]
  const byDist = (method: string) => data.dists.map((d) => evRows.find((r) => r.method === method && r.dist_m === d && r.job === job))
  const barRows = data.dists.flatMap((d) => {
    const rl = evRows.find((r) => r.method === 'porter_rl' && r.dist_m === d && r.job === job)
    const ru = evRows.find((r) => r.method === 'rule' && r.dist_m === d && r.job === job)
    return [
      ...(rl ? [{ key: `rl${d}`, label: `${d} m · RL`, segs: [{ key: 's', label: 'success %', color: C.accent, value: pct(rl.success) }] }] : []),
      ...(ru ? [{ key: `ru${d}`, label: `${d} m · rule`, segs: [{ key: 's', label: 'success %', color: C.fg2, value: pct(ru.success) }] }] : []),
    ]
  })
  const trips = evRows.find((r) => r.job === 'all')?.trips ?? 0
  const latestRL = byDist('porter_rl').filter(Boolean)
  const firstRL = latestRL.length ? latestRL[0] : undefined
  const ruleAt = firstRL ? evRows.find((r) => r.method === 'rule' && r.dist_m === firstRL.dist_m && r.job === job) : undefined

  return (
    <div className="min-h-screen bg-bg">
      <header className="relative overflow-hidden border-b border-line">
        <div className="pointer-events-none absolute inset-0 opacity-40" aria-hidden>
          <Aurora colorStops={[C.cyan, C.accent, C.warn]} amplitude={0.8} blend={0.6} speed={0.4} />
        </div>
        <div className="relative mx-auto flex max-w-[1400px] flex-col gap-3 px-4 py-6 md:px-6 md:py-8">
          <div className="flex flex-wrap items-center justify-between gap-3">
            <a href="/" className="text-xs text-fg-2 hover:text-fg">← {t('p2r_back')}</a>
            <div className="flex items-center gap-3 text-xs text-fg-mute">
              <Badge tone={data.training_alive ? 'good' : 'neutral'} dot>{data.training_alive ? t('p2r_training') : t('p2r_idle')}</Badge>
              <span className="num">{t('p2r_updated', { t: new Date(data.updated * 1000).toLocaleString() })}</span>
              <Segmented size="sm" label="Language" value={lang} onChange={(v) => setLang(v as 'en' | 'ja')} options={[{ value: 'en', label: 'EN' }, { value: 'ja', label: '日本語' }]} />
            </div>
          </div>
          <h1 className="text-3xl font-semibold md:text-4xl">
            <GradientText colors={[C.cyan, C.accent, C.warn, C.cyan]} animationSpeed={10}>{t('p2r_title')}</GradientText>
          </h1>
          <p className="max-w-[90ch] text-sm text-fg-2">{t('p2r_sub')}</p>
          <div className="grid gap-3 sm:grid-cols-2 xl:grid-cols-4">
            <Big label={t('p2r_h_success')} value={last ? pct(last.success) : null} digits={0} unit="%" tone={last && last.success >= last.rule_success ? C.accent : C.warn} />
            <Big label={t('p2r_h_rule')} value={last ? pct(last.rule_success) : null} digits={0} unit="%" tone={C.fg2} />
            <Big label={t('p2r_h_dist')} value={data.state.dist ?? (last ? Number(last.dist) : null)} digits={0} unit="m" />
            <Big label={t('p2r_h_steps')} value={data.state.steps != null ? data.state.steps / 1e6 : last ? last.steps / 1e6 : null} digits={2} unit="M" />
          </div>
          <Segmented label={t('p2r_view')} value={view} onChange={chooseView}
            options={[{ value: 'figures', label: t('fg_title') }, { value: 'explore', label: t('p2r_view_explore') }]} />
        </div>
      </header>

      <main className="mx-auto flex max-w-[1400px] flex-col gap-4 px-4 py-5 md:px-6">
        {view === 'figures' ? <Section title={t('fg_title')} note={t('fg_section_note')}>
          <FigureGallery study="minipod_routing" />
        </Section> : <>
        <Section title={t('p2r_s_curve')} note={t('p2r_s_curve_n')}>
          <Segmented label={t('p2r_curve_measure')} value={curve} onChange={setCurve}
            options={[{ value: 'success', label: t('p2r_c_success') }, { value: 'jobs', label: t('p2r_c_jobs') }, { value: 'safety', label: t('p2r_c_safety') }, { value: 'dist', label: t('p2r_c_dist') }]} />
          {prog.length ? <LineChart series={series} xLabel="training steps" unit={curve === 'dist' ? 'm' : ''} digits={curve === 'dist' ? 0 : 1}
            aria="Porter learning curve" xFmt={(v) => `${fmtN(v / 1e6, 1)}M`} /> : <EmptyState>{t('p2r_none_curve')}</EmptyState>}
        </Section>

        <Section title={t('p2r_s_eval')} note={t('p2r_s_eval_n', { n: trips })}>
          {data.evals.length ? <>
            <div className="grid gap-3 md:grid-cols-3">
              <Select label={t('p2r_eval_pick')} value={evName} onChange={setEv} options={data.evals.slice().reverse().map((e) => ({ value: e, label: e }))} />
              <Select label={t('p2r_job')} value={job} onChange={setJob} options={JOBS.map((j) => ({ value: j, label: t(`p2r_j_${j}`) }))} />
              <div className="flex items-end gap-2 text-xs text-fg-mute">
                {firstRL && ruleAt && <span className="num">{firstRL.dist_m} m: RL {fmtN(pct(firstRL.success), 0)} % · rule {fmtN(pct(ruleAt.success), 0)} %</span>}
              </div>
            </div>
            <Bars rows={barRows} unit="%" digits={0} aria="Success by trip length" labelWidth={110} />
          </> : <EmptyState>{t('p2r_none_eval')}</EmptyState>}
        </Section>

        <Section title={t('p2r_s_sheet')} note={t('p2r_s_sheet_n', { f: data.sheet_file })}>
          {evRows.length ? <div className="overflow-x-auto">
            <table className="num w-full border-collapse text-xs">
              <thead><tr className="text-fg-mute">{['p2r_col_method', 'p2r_col_dist', 'p2r_col_job', 'p2r_col_trips', 'p2r_col_success', 'p2r_col_hit', 'p2r_col_stuck', 'p2r_col_timeout', 'p2r_col_road', 'p2r_col_red', 'p2r_col_bumps', 'p2r_col_ttime'].map((k, i) =>
                <th key={k} className={`border-b border-line px-2 py-1.5 font-medium ${i > 2 ? 'text-right' : 'text-left'}`}>{t(k)}</th>)}</tr></thead>
              <tbody>{evRows.map((r) => <tr key={`${r.method}${r.dist_m}${r.job}`} className={`hover:bg-muted/60 ${r.job === 'all' ? 'font-semibold' : 'text-fg-2'}`}>
                <td className="border-b border-line/50 px-2 py-1.5 font-sans">{t(r.method === 'rule' ? 'p2r_m_rule' : 'p2r_m_rl')}</td>
                <td className="border-b border-line/50 px-2 py-1.5">{r.dist_m}</td>
                <td className="border-b border-line/50 px-2 py-1.5 font-sans">{t(`p2r_j_${r.job}`)}</td>
                <td className="border-b border-line/50 px-2 py-1.5 text-right">{r.trips}</td>
                <td className="border-b border-line/50 px-2 py-1.5 text-right" style={{ color: r.method === 'rule' ? C.fg2 : C.accent }}>{fmtN(pct(r.success), 0)} %</td>
                <td className="border-b border-line/50 px-2 py-1.5 text-right" style={{ color: r.hit_pedestrian > 0 ? C.danger : undefined }}>{fmtN(pct(r.hit_pedestrian), 0)} %</td>
                <td className="border-b border-line/50 px-2 py-1.5 text-right">{fmtN(pct(r.stuck), 0)} %</td>
                <td className="border-b border-line/50 px-2 py-1.5 text-right">{fmtN(pct(r.timeout), 0)} %</td>
                <td className="border-b border-line/50 px-2 py-1.5 text-right">{fmtN(r.road_s, 1)}</td>
                <td className="border-b border-line/50 px-2 py-1.5 text-right">{fmtN(r.red_s, 1)}</td>
                <td className="border-b border-line/50 px-2 py-1.5 text-right">{fmtN(r.bumps, 1)}</td>
                <td className="border-b border-line/50 px-2 py-1.5 text-right">{fmtN(r.time_s, 0)}</td>
              </tr>)}</tbody>
            </table>
          </div> : <EmptyState>{t('p2r_none_eval')}</EmptyState>}
        </Section>

        <Section title={t('p2r_s_checks')} note={t('p2r_s_checks_n')}>
          {data.checks.length ? <div className="overflow-x-auto">
            <table className="w-full border-collapse text-xs">
              <thead><tr className="text-fg-mute">{['p2r_col_time', 'p2r_col_steps', 'p2r_col_dist', 'p2r_col_success', 'p2r_col_rule', 'p2r_col_note'].map((k) =>
                <th key={k} className="border-b border-line px-2 py-1.5 text-left font-medium">{t(k)}</th>)}</tr></thead>
              <tbody>{data.checks.slice().reverse().map((c, i) => <tr key={i} className="hover:bg-muted/60">
                <td className="num border-b border-line/50 px-2 py-1.5 whitespace-nowrap">{c.time}</td>
                <td className="num border-b border-line/50 px-2 py-1.5">{c.steps}</td>
                <td className="num border-b border-line/50 px-2 py-1.5">{c.dist}</td>
                <td className="num border-b border-line/50 px-2 py-1.5">{c.success}</td>
                <td className="num border-b border-line/50 px-2 py-1.5">{c.rule}</td>
                <td className="border-b border-line/50 px-2 py-1.5 text-fg-2">{c.note}</td>
              </tr>)}</tbody>
            </table>
          </div> : <EmptyState>{t('p2r_none_checks')}</EmptyState>}
        </Section>
        </>}
      </main>
    </div>
  )
}
