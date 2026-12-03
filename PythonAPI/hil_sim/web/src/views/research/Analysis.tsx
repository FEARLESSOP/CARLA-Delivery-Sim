// Analysis: pick a source (the published study data or any run), the methods (one, several or
// all), the reference, the metric and the scenario; then compare (per-metric bars with 95 % CI, box
// plots over replications, per-scenario bars, paired differences vs the reference with p-values,
// value in each replication) or open one method's own tab (summary, training curve, comparisons).
// 分析：データ源・手法・基準・指標・シナリオを選び、比較図または手法ごとのタブを表示。
import { useMemo, useState } from 'react'
import { useT } from '@/lib/i18n'
import { C } from '@/lib/colors'
import { Badge, EmptyState, Select } from '@/components/ui'
import { cn } from '@/lib/utils'
import { ForestPlot, LineChart, fmtN, type ForestRow } from '../paper1/charts'
import { GroupBarsChart } from '../figures/charts'
import { api, useLoad } from './api'
import { BoxPlot, CIBars, type CIRow } from './charts'
import { methodIndex } from './common'
import { bonferroni, boxOf, fmtP, paired, quantile, sd, summarize, values } from './stats'
import { ciOf, isActive, isNum, type Metric, type PairedRow, type RunDetail, type RunEntry, type Study } from './types'

const ALL = '__all__'

function digitsOf(m: Metric, sample: number | null | undefined): number {
  if (isNum(m.digits)) return m.digits
  const a = Math.abs(sample ?? 0)
  return a >= 100 ? 0 : a >= 10 ? 1 : a >= 1 ? 2 : 3
}

function Fig({ title, sub, children, className }: { title: string; sub?: string; children: React.ReactNode; className?: string }) {
  return (
    <figure className={cn('flex min-w-0 flex-col gap-2 rounded-xl border border-line bg-card/70 p-4', className)}>
      <figcaption>
        <span className="block text-sm font-semibold text-fg">{title}</span>
        {sub && <span className="block text-[11px] text-fg-mute">{sub}</span>}
      </figcaption>
      {children}
    </figure>
  )
}

/** Everything the charts need, derived from one run's detail. / 1 実行の詳細から図の材料を作る */
function useModel(study: Study, d: RunDetail | null) {
  return useMemo(() => {
    const order = study.methods.map((m) => m.id)
    const present = new Set<string>([...(d?.methods ?? []), ...Object.keys(d?.replications ?? {}), ...Object.keys(d?.summary ?? {})])
    const methods = [...order.filter((m) => present.has(m)), ...[...present].filter((m) => !order.includes(m))]
    const scen = new Set<string>()
    for (const reps of Object.values(d?.replications ?? {})) for (const r of reps) if (r.scenario) scen.add(String(r.scenario))
    const numericKeys = new Set<string>()
    for (const reps of Object.values(d?.replications ?? {})) for (const r of reps.slice(0, 5))
      for (const [k, v] of Object.entries(r)) if (k !== 'replication' && k !== 'scenario' && typeof v === 'number') numericKeys.add(k)
    for (const s of Object.values(d?.summary ?? {})) for (const k of Object.keys(s)) numericKeys.add(k)
    let metrics: Metric[] = study.metrics.filter((m) => numericKeys.has(m.key))
    if (!metrics.length) metrics = [...numericKeys].map((k) => ({ key: k, label: k }))
    return { methods, scenarios: [...scen], metrics }
  }, [study, d])
}

export default function Analysis({ study, runs, source, setSource }: {
  study: Study; runs: RunEntry[]; source: string | null; setSource: (id: string) => void
}) {
  const t = useT()
  const entry = runs.find((r) => r.id === source)
  const { data: d, error } = useLoad(source ? `run:${source}` : null, () => api.run(source!), entry && isActive(entry.status) ? 5000 : 0)
  const model = useModel(study, d)
  const idx = methodIndex(study)
  const col = (m: string) => idx[m]?.color ?? C.mute
  const nameOf = (m: string) => idx[m]?.m.name ?? m

  const [selRaw, setSel] = useState<string[] | null>(null)          // null = all / null は全部
  const [refRaw, setRef] = useState<string | null>(null)
  const [metricRaw, setMetric] = useState<string | null>(null)
  const [scenario, setScenario] = useState<string>(ALL)
  const [tab, setTab] = useState<string>('compare')
  const [srcSeen, setSrcSeen] = useState(source)
  if (srcSeen !== source) { setSrcSeen(source); setSel(null); setRef(null); setScenario(ALL); setTab('compare') }

  const sel = (selRaw ?? model.methods).filter((m) => model.methods.includes(m))
  const ref = refRaw && model.methods.includes(refRaw) ? refRaw
    : study.reference && model.methods.includes(study.reference) ? study.reference : model.methods[0] ?? ''
  const metric = model.metrics.find((m) => m.key === metricRaw) ?? model.metrics[0]
  const scen = scenario === ALL || !model.scenarios.includes(scenario) ? null : scenario
  const reps = d?.replications ?? {}

  const cell = (m: string, key: string, s: string | null) => {
    const srv = !s ? d?.summary?.[m]?.[key] : undefined
    if (srv && isNum(srv.mean)) { const ci = ciOf(srv.mean, srv.ci95); return { mean: srv.mean, lo: ci?.[0] ?? null, hi: ci?.[1] ?? null, n: srv.n ?? null } }
    const v = values(reps[m], key, s)
    const x = summarize(v)
    return { mean: x.mean, lo: x.lo, hi: x.hi, n: x.n ?? null }
  }
  /** a − b on one metric: the server's row when it has one, else computed from replications / サーバの行か自前計算 */
  const pairFor = (a: string, b: string, key: string, s: string | null): PairedRow | null => {
    if (!s) {
      const srv = (d?.paired ?? []).find((p) => p.metric === key && !p.scenario && ((p.a === a && p.b === b)))
      if (srv) return srv
      const rev = (d?.paired ?? []).find((p) => p.metric === key && !p.scenario && p.a === b && p.b === a)
      if (rev && isNum(rev.diff)) {
        const ci = ciOf(rev.diff, rev.ci95)
        return { ...rev, a, b, diff: -rev.diff, ci95: ci ? [-ci[1], -ci[0]] : null }
      }
    }
    if (!reps[a] || !reps[b]) return null
    const p = paired(reps[a], reps[b], key, a, b, s)
    return p.n ? p : null
  }

  const sources = [...runs].sort((a, b) => Number(b.type === 'study') - Number(a.type === 'study'))
  const hasData = !!d && (Object.keys(reps).length > 0 || Object.keys(d.summary ?? {}).length > 0)

  /* ------------------------------------------------ comparison material */
  const better = metric?.better ?? 'higher'
  const unit = metric?.unit ?? ''
  const metricRows = (key: string, m: Metric): CIRow[] => {
    const rows = sel.map((x) => ({ key: x, label: x, color: col(x), ...cell(x, key, scen), note: nameOf(x) }))
    const valid = rows.filter((r) => isNum(r.mean))
    const best = valid.length > 1 ? valid.reduce((a, b) => ((m.better ?? 'higher') === 'lower' ? (b.mean! < a.mean! ? b : a) : (b.mean! > a.mean! ? b : a))).key : null
    return rows.map((r) => ({ ...r, best: r.key === best }))
  }
  const dg = metric ? digitsOf(metric, cell(sel[0] ?? ref, metric.key, scen).mean) : 2
  const compRows = metric ? bonferroni(sel.filter((m) => m !== ref).map((m) => pairFor(m, ref, metric.key, scen)).filter((p): p is PairedRow => !!p)) : []
  const forest: ForestRow[] = compRows.flatMap((p) => {
    const ci = ciOf(p.diff, p.ci95)
    if (!isNum(p.diff) || !ci) return []
    return [{ key: p.a, label: p.a, color: col(p.a), diff: p.diff, lo: ci[0], hi: ci[1], sig: ci[0] > 0 || ci[1] < 0, n: p.n ?? 0, note: `vs ${ref}` }]
  })
  const boxRows = metric ? sel.map((m) => {
    const rs = (reps[m] ?? []).filter((r) => !scen || r.scenario === scen)
    const pts = rs.map((r) => ({ v: Number(r[metric.key]), label: `${r.scenario ?? ''} #${r.replication}` })).filter((p) => isFinite(p.v))
    return { key: m, label: m, color: col(m), box: boxOf(pts.map((p) => p.v)), points: pts }
  }) : []
  const hasReps = boxRows.some((b) => b.points.length > 0)
  const groupSpec = metric && model.scenarios.length > 1 && hasReps ? {
    type: 'groupbars' as const, groups: model.scenarios, y_label: `${metric.label}${unit ? ` (${unit})` : ''}`,
    series: sel.map((m) => ({ key: m, label: m, color: col(m), values: model.scenarios.map((s) => {
      const x = summarize(values(reps[m], metric.key, s)); return isNum(x.mean) ? [x.mean, x.lo ?? x.mean, x.hi ?? x.mean] : null }) })),
  } : null
  const repSeries = useMemo(() => {
    if (!metric) return []
    const keyOf = (r: { scenario?: string | null; replication: number | string }) => `${r.scenario ?? ''}|${r.replication}`
    const keys = new Set<string>()
    for (const m of sel) for (const r of reps[m] ?? []) if (!scen || r.scenario === scen) keys.add(keyOf(r))
    const scenOrder = (k: string) => model.scenarios.indexOf(k.split('|')[0])
    const ordered = [...keys].sort((a, b) => scenOrder(a) - scenOrder(b) || Number(a.split('|')[1]) - Number(b.split('|')[1]) || a.localeCompare(b))
    const pos = new Map(ordered.map((k, i) => [k, i + 1]))
    return sel.map((m) => ({ key: m, label: m, color: col(m), points: (reps[m] ?? []).filter((r) => !scen || r.scenario === scen)
      .map((r) => ({ x: pos.get(keyOf(r)) ?? 0, y: Number(r[metric.key]) })).filter((p) => p.x > 0 && isFinite(p.y)).sort((a, b) => a.x - b.x) }))
  }, [metric?.key, sel.join(), scen, reps, model.scenarios])

  const ciNote = t('rs_ci_note')
  const words = { median: t('rs_w_median'), quartiles: t('rs_w_quart'), whiskers: t('rs_w_whisk'), mean: t('rs_w_mean'), n: t('rs_w_n') }

  return (
    <div className="flex flex-col gap-4">
      {/* controls / 操作 */}
      <div className="grid grid-cols-1 gap-3 rounded-xl border border-line bg-card/60 p-4 md:grid-cols-2 xl:grid-cols-4">
        <Select label={t('rs_a_source')} value={source ?? ''} onChange={(v) => v && setSource(v)}
          options={[...(source ? [] : [{ value: '', label: t('rs_a_pick') }]), ...sources.map((r) => ({ value: r.id, label: `${r.name}${r.status !== 'done' ? ` · ${t(`rs_s_${r.status}`)}` : ''}`,
            group: r.type === 'study' ? t('rs_a_published') : t('rs_a_runs') }))]} />
        <Select label={t('rs_a_ref')} value={ref} onChange={setRef} help={t('rs_a_ref_help')}
          options={model.methods.map((m) => ({ value: m, label: `${m} · ${nameOf(m)}` }))} />
        <Select label={t('rs_a_metric')} value={metric?.key ?? ''} onChange={setMetric}
          options={model.metrics.map((m) => ({ value: m.key, label: `${m.label}${m.unit ? ` (${m.unit})` : ''}${m.better ? ` · ${t(m.better === 'lower' ? 'rs_lower' : 'rs_higher')}` : ''}` }))} />
        <Select label={t('rs_a_scenario')} value={scen ?? ALL} onChange={setScenario} disabled={!model.scenarios.length}
          help={model.scenarios.length ? undefined : t('rs_a_no_scen')}
          options={[{ value: ALL, label: t('rs_a_all_scen') }, ...model.scenarios.map((s) => ({ value: s, label: s }))]} />
        <div className="flex flex-col gap-2 md:col-span-2 xl:col-span-4">
          <div className="flex flex-wrap items-center gap-2 text-sm">
            <span className="text-fg-mute">{t('rs_a_methods')}</span>
            <button type="button" className="text-xs text-accent hover:underline" onClick={() => setSel(null)}>{t('rs_all')}</button>
            <button type="button" className="text-xs text-fg-mute hover:underline" onClick={() => setSel([ref])}>{t('rs_a_only_ref')}</button>
            <span className="num text-xs text-fg-mute">{t('rs_n_selected', { n: sel.length, t: model.methods.length })}</span>
          </div>
          <div className="flex flex-wrap gap-1.5" role="group" aria-label={t('rs_a_methods')}>
            {model.methods.map((m) => {
              const on = sel.includes(m)
              return (
                <button key={m} type="button" aria-pressed={on} title={nameOf(m)}
                  onClick={(e) => {
                    // click = toggle; Shift/Ctrl/Cmd-click = only this one / クリックで切替、修飾キーで単独
                    if (e.shiftKey || e.ctrlKey || e.metaKey) { setSel([m]); return }
                    setSel(on ? sel.filter((x) => x !== m) : model.methods.filter((x) => x === m || sel.includes(x)))
                  }}
                  className={cn('inline-flex items-center gap-1.5 rounded-full border px-2.5 py-1 text-xs transition-colors',
                    on ? 'border-line-strong bg-card-2 text-fg' : 'border-line text-fg-mute line-through opacity-60 hover:opacity-100')}>
                  <i className="h-2.5 w-2.5 rounded-sm" style={{ background: col(m) }} aria-hidden />
                  <span className="num">{m}</span>{m === ref && <span className="text-[10px] text-fg-mute">({t('rs_reference')})</span>}
                </button>
              )
            })}
          </div>
          <p className="text-[11px] text-fg-mute">{t('rs_a_chip_help')}</p>
        </div>
      </div>

      {!source && <EmptyState>{t('rs_a_none')}</EmptyState>}
      {source && error && <p className="text-sm text-danger" role="alert">{t('rs_run_error', { e: error })}</p>}
      {source && !d && !error && <EmptyState>{t('rs_loading')}</EmptyState>}
      {d && !hasData && <EmptyState>{isActive(d.status) ? t('rs_a_wait') : t('rs_a_nodata')}</EmptyState>}

      {d && hasData && metric && <>
        <div role="tablist" aria-label={t('rs_a_tabs')} className="flex flex-wrap gap-1 border-b border-line">
          {['compare', ...sel].map((k) => (
            <button key={k} role="tab" type="button" aria-selected={tab === k} onClick={() => setTab(k)}
              className={cn('-mb-px inline-flex items-center gap-1.5 border-b-2 px-3 py-2 text-sm transition-colors',
                tab === k ? 'border-accent text-fg' : 'border-transparent text-fg-mute hover:text-fg')}>
              {k !== 'compare' && <i className="h-2.5 w-2.5 rounded-sm" style={{ background: col(k) }} aria-hidden />}
              {k === 'compare' ? t('rs_a_compare') : k}
            </button>
          ))}
        </div>

        {(tab === 'compare' || !sel.includes(tab)) ? (
          <div className="flex flex-col gap-4">
            {isActive(d.status) && <Badge tone="info" dot>{t('rs_a_partial', { p: Math.round((d.progress ?? 0) * 100) })}</Badge>}
            <p className="max-w-[110ch] text-xs text-fg-mute">{ciNote}</p>
            {/* per-metric bars / 指標ごとの棒 */}
            <div className="grid grid-cols-1 gap-4 lg:grid-cols-2 2xl:grid-cols-3">
              {[metric, ...model.metrics.filter((m) => m.key !== metric.key)].map((m) => {
                const rows = metricRows(m.key, m)
                return (
                  <Fig key={m.key} title={`${m.label}${m.unit ? ` (${m.unit})` : ''}`} className={m.key === metric.key ? 'border-accent/50' : undefined}
                    sub={`${t(m.better === 'lower' ? 'rs_lower' : 'rs_higher')} · ${t('rs_bars_sub')}${scen ? ` · ${scen}` : ''}`}>
                    <CIBars rows={rows} unit={m.unit ?? ''} digits={digitsOf(m, rows.find((r) => isNum(r.mean))?.mean)} aria={`${m.label}: ${t('rs_bars_sub')}`} ciText={t('rs_ci95')} />
                  </Fig>
                )
              })}
            </div>

            <div className="grid grid-cols-1 gap-4 xl:grid-cols-2">
              <Fig title={t('rs_box_title', { m: metric.label })} sub={t('rs_box_sub')}>
                {hasReps ? <BoxPlot rows={boxRows} unit={unit} digits={dg} aria={t('rs_box_title', { m: metric.label })} words={words} />
                  : <EmptyState>{t('rs_no_reps')}</EmptyState>}
              </Fig>
              <Fig title={t('rs_forest_title', { m: metric.label, r: ref })} sub={t(better === 'lower' ? 'rs_forest_sub_lower' : 'rs_forest_sub')}>
                {forest.length ? <ForestPlot rows={forest} unit={unit} digits={dg} lowerBetter={better === 'lower'} aria={t('rs_forest_title', { m: metric.label, r: ref })} />
                  : <EmptyState>{sel.filter((m) => m !== ref).length ? t('rs_no_pairs') : t('rs_pick_two')}</EmptyState>}
              </Fig>
            </div>

            {compRows.length > 0 && <PairTable rows={compRows} metricOf={() => metric} digitsFor={() => dg} nameOf={nameOf} col={col} />}

            {groupSpec && !scen && (
              <Fig title={t('rs_scen_title', { m: metric.label })} sub={t('rs_scen_sub')}><GroupBarsChart spec={groupSpec} /></Fig>
            )}
            {hasReps && (
              <Fig title={t('rs_rep_title', { m: metric.label })} sub={t('rs_rep_sub')}>
                <LineChart series={repSeries} xLabel={t('rs_replication')} unit={unit} digits={dg} aria={t('rs_rep_title', { m: metric.label })} height={260} xFmt={(v) => `#${Math.round(v)}`} />
              </Fig>
            )}

            <Fig title={t('rs_sum_title')} sub={t('rs_sum_sub')}>
              <div className="overflow-x-auto">
                <table className="w-full min-w-[640px] text-xs">
                  <thead className="text-fg-mute"><tr>
                    <th scope="col" className="px-2 py-1.5 text-left font-medium">{t('rs_c_method')}</th>
                    {model.metrics.map((m) => <th key={m.key} scope="col" className="px-2 py-1.5 text-right font-medium">{m.label}{m.unit ? ` (${m.unit})` : ''}</th>)}
                  </tr></thead>
                  <tbody>{sel.map((x) => (
                    <tr key={x} className="border-t border-line">
                      <th scope="row" className="px-2 py-1.5 text-left font-medium text-fg"><span className="inline-flex items-center gap-1.5"><i className="h-2.5 w-2.5 rounded-sm" style={{ background: col(x) }} aria-hidden />{x}</span></th>
                      {model.metrics.map((m) => {
                        const rows = metricRows(m.key, m), r = rows.find((y) => y.key === x)!
                        const dgt = digitsOf(m, r.mean), half = isNum(r.lo) && isNum(r.hi) ? (r.hi - r.lo) / 2 : null
                        return <td key={m.key} className={cn('num px-2 py-1.5 text-right', r.best ? 'font-semibold text-accent' : 'text-fg-2')}>
                          {r.best ? '★ ' : ''}{fmtN(r.mean, dgt)}{half != null && <span className="text-fg-mute"> ± {fmtN(half, dgt)}</span>}</td>
                      })}
                    </tr>))}</tbody>
                </table>
              </div>
            </Fig>
          </div>
        ) : (
          <MethodTab key={tab} study={study} method={tab} others={model.methods.filter((m) => m !== tab)} defaultVs={tab === ref ? model.methods.find((m) => m !== tab) ?? '' : ref}
            metrics={model.metrics} cell={cell} pairFor={pairFor} reps={reps} scen={scen} col={col} nameOf={nameOf} />
        )}
      </>}
    </div>
  )
}

/* ------------------------------------------------------------ paired table */
function PairTable({ rows, metricOf, digitsFor, nameOf, col, showMetric }: {
  rows: PairedRow[]; metricOf: (k: string) => Metric | undefined; digitsFor: (k: string) => number
  nameOf: (m: string) => string; col: (m: string) => string; showMetric?: boolean
}) {
  const t = useT()
  return (
    <div className="overflow-x-auto rounded-xl border border-line">
      <table className="w-full min-w-[760px] text-xs">
        <caption className="px-3 py-2 text-left text-[11px] text-fg-mute">{t('rs_pair_caption')}</caption>
        <thead className="bg-card-2/60 text-fg-mute"><tr>
          <th scope="col" className="px-3 py-1.5 text-left font-medium">{t('rs_c_contrast')}</th>
          {showMetric && <th scope="col" className="px-3 py-1.5 text-left font-medium">{t('rs_a_metric')}</th>}
          <th scope="col" className="px-3 py-1.5 text-right font-medium">{t('rs_c_diff')}</th>
          <th scope="col" className="px-3 py-1.5 text-right font-medium">{t('rs_ci95')}</th>
          <th scope="col" className="px-3 py-1.5 text-right font-medium">{t('rs_c_pt')}</th>
          <th scope="col" className="px-3 py-1.5 text-right font-medium">{t('rs_c_pw')}</th>
          <th scope="col" className="px-3 py-1.5 text-right font-medium">{t('rs_c_pb')}</th>
          <th scope="col" className="px-3 py-1.5 text-right font-medium">n</th>
          <th scope="col" className="px-3 py-1.5 text-left font-medium">{t('rs_c_verdict')}</th>
        </tr></thead>
        <tbody>{rows.map((p, i) => {
          const ci = ciOf(p.diff, p.ci95)
          const sig = isNum(p.p_bonferroni) ? p.p_bonferroni < 0.05 : !!ci && (ci[0] > 0 || ci[1] < 0)
          const metric = metricOf(p.metric), digits = digitsFor(p.metric)
          const lowerBetter = (metric?.better ?? 'higher') === 'lower'
          const good = isNum(p.diff) && (lowerBetter ? p.diff < 0 : p.diff > 0)
          return (
            <tr key={`${p.a}-${p.b}-${p.metric}-${i}`} className="border-t border-line">
              <th scope="row" className="px-3 py-1.5 text-left font-medium text-fg" title={`${nameOf(p.a)} − ${nameOf(p.b)}`}>
                <span className="inline-flex items-center gap-1.5"><i className="h-2.5 w-2.5 rounded-sm" style={{ background: col(p.a) }} aria-hidden />{p.a} − {p.b}</span>
              </th>
              {showMetric && <td className="px-3 py-1.5 text-fg-2">{metric ? `${metric.label}${metric.unit ? ` (${metric.unit})` : ''}` : p.metric}</td>}
              <td className="num px-3 py-1.5 text-right text-fg">{fmtN(p.diff, digits, true)}</td>
              <td className="num px-3 py-1.5 text-right text-fg-mute">{ci ? `${fmtN(ci[0], digits, true)} … ${fmtN(ci[1], digits, true)}` : '–'}</td>
              <td className="num px-3 py-1.5 text-right text-fg-2">{fmtP(p.p_t)}</td>
              <td className="num px-3 py-1.5 text-right text-fg-2">{fmtP(p.p_wilcoxon)}</td>
              <td className={cn('num px-3 py-1.5 text-right', sig ? 'font-semibold text-fg' : 'text-fg-2')}>{fmtP(p.p_bonferroni)}</td>
              <td className="num px-3 py-1.5 text-right text-fg-mute">{p.n ?? '–'}</td>
              <td className="px-3 py-1.5">
                {sig ? <Badge tone={good ? 'good' : 'bad'}>{good ? t('rs_v_better') : t('rs_v_worse')}</Badge> : <Badge tone="neutral">{t('rs_v_luck')}</Badge>}
              </td>
            </tr>
          )
        })}</tbody>
      </table>
    </div>
  )
}

/* ------------------------------------------------------------ method tab */
type Cell = { mean: number | null; lo: number | null; hi: number | null; n: number | null }
function MethodTab({ study, method, others, defaultVs, metrics, cell, pairFor, reps, scen, col, nameOf }: {
  study: Study; method: string; others: string[]; defaultVs: string; metrics: Metric[]
  cell: (m: string, key: string, s: string | null) => Cell; pairFor: (a: string, b: string, key: string, s: string | null) => PairedRow | null
  reps: NonNullable<RunDetail['replications']>; scen: string | null; col: (m: string) => string; nameOf: (m: string) => string
}) {
  const t = useT()
  const m = study.methods.find((x) => x.id === method)
  const [vs, setVs] = useState(defaultVs)
  const [curve, setCurve] = useState<string | null>(null)
  const trainUrl = m?.learned ? study.training_url ?? (study.id === 'paper1' ? '/rl/paper1/data' : null) : null
  const { data: training } = useLoad(trainUrl ? `train:${trainUrl}` : null, () => api.training(trainUrl!))
  const trainKeys = Object.keys(training ?? {}).filter((k) => k.split('|')[1] === method)
  const curveKeys = [...new Set(trainKeys.flatMap((k) => (training![k] ?? []).slice(0, 3).flatMap((p) => Object.keys(p))))].filter((k) => k.startsWith('val_') || k === 'ep_reward')
  const curveKey = curve && curveKeys.includes(curve) ? curve : curveKeys.find((k) => k === 'val_ontime30_per_h') ?? curveKeys[0]
  const trainSeries = curveKey ? trainKeys.map((k, i) => {
    const [world, , seed] = k.split('|')
    return { key: k, label: `${world} s${seed}`, color: col(method), dash: i % 2 === 1,
      points: (training![k] ?? []).filter((p) => isNum(p.steps) && isNum(p[curveKey])).map((p) => ({ x: p.steps as number, y: p[curveKey] as number })) }
  }).filter((s) => s.points.length) : []
  const comps = vs ? bonferroni(metrics.map((mt) => pairFor(method, vs, mt.key, scen)).filter((p): p is PairedRow => !!p)) : []

  return (
    <div className="flex flex-col gap-4">
      <div className="flex flex-wrap items-start gap-3 rounded-xl border border-line bg-card/60 p-4">
        <i className="mt-1 h-4 w-4 rounded" style={{ background: col(method) }} aria-hidden />
        <div className="min-w-0 flex-1">
          <h3 className="text-base font-semibold text-fg"><span className="num">{method}</span> · {nameOf(method)}</h3>
          {m?.desc && <p className="text-xs text-fg-mute">{m.desc}</p>}
        </div>
        <Badge tone={m?.learned ? 'info' : 'neutral'}>{m?.learned ? t('rs_m_learned_b') : t('rs_m_rule_b')}</Badge>
        {method === study.reference && <Badge>{t('rs_reference')}</Badge>}
      </div>

      <Fig title={t('rs_md_summary')} sub={`${t('rs_ci_short')}${scen ? ` · ${scen}` : ''}`}>
        <div className="overflow-x-auto">
          <table className="w-full min-w-[640px] text-xs">
            <thead className="text-fg-mute"><tr>
              {['rs_a_metric', 'rs_w_mean', 'rs_ci95', 'rs_w_median', 'rs_sd', 'rs_min', 'rs_max'].map((k, i) =>
                <th key={k} scope="col" className={cn('px-2 py-1.5 font-medium', i ? 'text-right' : 'text-left')}>{t(k)}</th>)}
              <th scope="col" className="px-2 py-1.5 text-right font-medium">n</th>
            </tr></thead>
            <tbody>{metrics.map((mt) => {
              const c = cell(method, mt.key, scen), v = values(reps[method], mt.key, scen), s = [...v].sort((a, b) => a - b)
              const dg = digitsOf(mt, c.mean)
              return (
                <tr key={mt.key} className="border-t border-line">
                  <th scope="row" className="px-2 py-1.5 text-left font-medium text-fg">{mt.label}{mt.unit ? ` (${mt.unit})` : ''}</th>
                  <td className="num px-2 py-1.5 text-right text-fg">{fmtN(c.mean, dg)}</td>
                  <td className="num px-2 py-1.5 text-right text-fg-mute">{isNum(c.lo) && isNum(c.hi) ? `${fmtN(c.lo, dg)} … ${fmtN(c.hi, dg)}` : '–'}</td>
                  <td className="num px-2 py-1.5 text-right text-fg-2">{s.length ? fmtN(quantile(s, 0.5), dg) : '–'}</td>
                  <td className="num px-2 py-1.5 text-right text-fg-2">{s.length > 1 ? fmtN(sd(s), dg) : '–'}</td>
                  <td className="num px-2 py-1.5 text-right text-fg-2">{s.length ? fmtN(s[0], dg) : '–'}</td>
                  <td className="num px-2 py-1.5 text-right text-fg-2">{s.length ? fmtN(s[s.length - 1], dg) : '–'}</td>
                  <td className="num px-2 py-1.5 text-right text-fg-mute">{c.n ?? s.length}</td>
                </tr>
              )
            })}</tbody>
          </table>
        </div>
      </Fig>

      <Fig title={t('rs_md_train')} sub={trainSeries.length ? t('rs_md_train_sub') : undefined}>
        {!m?.learned ? <EmptyState>{t('rs_md_no_train_rule')}</EmptyState>
          : !trainSeries.length ? <EmptyState>{training ? t('rs_md_no_train') : trainUrl ? t('rs_loading') : t('rs_md_no_train')}</EmptyState>
          : <>
            {curveKeys.length > 1 && <div className="max-w-xs"><Select label={t('rs_md_curve')} value={curveKey!} onChange={setCurve}
              options={curveKeys.map((k) => ({ value: k, label: k.replace(/^val_/, '') }))} /></div>}
            <LineChart series={trainSeries} xLabel={t('rs_steps')} unit="" digits={2} aria={t('rs_md_train')} height={260}
              xFmt={(v) => (v >= 1000 ? `${Math.round(v / 1000)}k` : String(v))} />
          </>}
      </Fig>

      <div className="flex flex-col gap-2">
        <div className="flex flex-wrap items-end gap-3">
          <h3 className="text-sm font-semibold text-fg">{t('rs_md_comps', { m: method })}</h3>
          {others.length > 0 && <div className="w-64"><Select label={t('rs_md_vs')} value={vs} onChange={setVs} options={others.map((o) => ({ value: o, label: `${o} · ${nameOf(o)}` }))} /></div>}
        </div>
        {comps.length ? <PairTable rows={comps} nameOf={nameOf} col={col} showMetric metricOf={(k) => metrics.find((x) => x.key === k)}
          digitsFor={(k) => { const mt = metrics.find((x) => x.key === k); return mt ? digitsOf(mt, cell(method, k, scen).mean) : 2 }} />
          : <EmptyState>{others.length ? t('rs_no_pairs') : t('rs_pick_two')}</EmptyState>}
      </div>
    </div>
  )
}
