// Run setup: world (practice / CARLA), run type cards, methods, the study's parameters (rendered
// from the descriptor, grouped Scenario / Experiment), and the "This run" column with the
// estimates and the Start button. A CARLA run asks first (it stops the running demo).
// 実行設定：世界・実行の種類・手法・パラメータ（記述子から）・見積もりと開始ボタン。CARLA は確認してから。
import { useEffect, useMemo, useRef, useState } from 'react'
import { Clock, Cpu, GitCompareArrows, HardDrive, Layers, MemoryStick, Play, PlayCircle, TriangleAlert } from 'lucide-react'
import { useLang, useT } from '@/lib/i18n'
import { Badge, Bar, Button, Segmented, Select, TextInput, Toggle } from '@/components/ui'
import { cn } from '@/lib/utils'
import { api, useLoad } from './api'
import { fmtSecs, isNum, type Param, type ParamValue, type RunType, type Study } from './types'
import { methodColor } from './common'

const EXPERIMENT_KEYS = new Set(['seeds', 'workers', 'train_seeds', 'first_seed', 'min_free_mem_gb', 'order_seeds'])

function defaults(ps: Param[] | undefined): Record<string, ParamValue> {
  return Object.fromEntries((ps ?? []).map((p) => [p.key, Array.isArray(p.default) ? [...p.default] as ParamValue : p.default]))
}

/** rough seconds of one replication when the descriptor has no cost table / 費用表が無いときの目安 */
function fallbackCost(method: string, world: string): number {
  if (world === 'carla') return 0
  if (/B5/i.test(method)) return 100
  if (/B4/i.test(method)) return 25
  return 2
}

export interface Estimate { sims: number; seconds: number; memGb: number; diskMb: number; perMethod: Record<string, number> }

export function estimate(study: Study, world: string, methods: string[], params: Record<string, ParamValue>): Estimate {
  const arr = (k: string) => (Array.isArray(params[k]) ? (params[k] as unknown[]).length : null)
  const n = (k: string, d: number) => (isNum(params[k]) ? (params[k] as number) : d)
  const cost = study.cost?.[world] ?? {}
  const perMethod: Record<string, number> = {}
  let seconds = 0, sims = 0, mem = 0, disk = 0
  if (world === 'carla') {
    const runs = arr('order_seeds') ?? n('seeds', 1)
    const perRun = (n('sim_minutes', 45) / Math.max(0.1, n('speed', 1)) + 1) * 60
    for (const m of methods) {
      perMethod[m] = runs; sims += runs
      seconds += runs * (cost[m]?.s_per_rep ?? perRun)            // one CARLA at a time / CARLA は 1 台ずつ
      disk += runs * (cost[m]?.disk_mb ?? 120)
    }
    mem = Math.max(12, ...methods.map((m) => cost[m]?.mem_gb ?? 0))
  } else {
    const days = n('seeds', 1), scen = arr('scenarios') ?? 1, train = arr('train_seeds') ?? 1
    const workers = Math.max(1, Math.min(8, n('workers', 1)))
    const learnedSet = new Set(study.methods.filter((m) => m.learned).map((m) => m.id))
    for (const m of methods) {
      const reps = days * scen * (learnedSet.has(m) ? train : 1)
      perMethod[m] = reps; sims += reps
      seconds += reps * (cost[m]?.s_per_rep ?? fallbackCost(m, world))
      disk += reps * (cost[m]?.disk_mb ?? 0.3)
    }
    seconds /= workers
    mem = 0.5 + workers * Math.max(0.6, ...methods.map((m) => cost[m]?.mem_gb ?? (/B5/i.test(m) ? 1.6 : 0.8)))
  }
  return { sims, seconds, memGb: mem, diskMb: disk, perMethod }
}

/* ------------------------------------------------------------- param inputs */
function NumStepper({ label, help, value, min, max, step, unit, isInt, onChange }: {
  label: string; help?: string; value: number; min?: number; max?: number; step: number; unit?: string; isInt: boolean; onChange: (v: number) => void
}) {
  const [text, setText] = useState(String(value))
  useEffect(() => { setText(String(value)) }, [value])
  const clampV = (v: number) => {
    let x = Math.max(min ?? -Infinity, Math.min(max ?? Infinity, v))
    x = isInt ? Math.round(x) : Math.round(x * 1000) / 1000
    return x
  }
  return (
    <div className="flex flex-col gap-1 py-1.5">
      <div className="flex items-center justify-between gap-3">
        <span className="text-sm text-fg">{label}</span>
        <div className="flex items-center rounded-lg border border-line bg-surface">
          <button type="button" aria-label={`${label} −`} className="h-9 w-9 rounded-l-lg text-lg text-fg-2 hover:bg-muted disabled:opacity-40"
            disabled={min != null && value <= min} onClick={() => onChange(clampV(value - step))}>−</button>
          <input aria-label={label} className="num h-9 w-16 bg-transparent text-center text-sm text-fg outline-none" value={text} inputMode="decimal"
            onChange={(e) => setText(e.target.value)}
            onBlur={() => { const v = Number(text); if (text.trim() !== '' && isFinite(v)) onChange(clampV(v)); else setText(String(value)) }}
            onKeyDown={(e) => { if (e.key === 'Enter') (e.target as HTMLInputElement).blur() }} />
          <button type="button" aria-label={`${label} +`} className="h-9 w-9 rounded-r-lg text-lg text-fg-2 hover:bg-muted disabled:opacity-40"
            disabled={max != null && value >= max} onClick={() => onChange(clampV(value + step))}>+</button>
          {unit && <span className="pr-2.5 text-xs text-fg-mute">{unit}</span>}
        </div>
      </div>
      {help && <p className="text-xs text-fg-mute">{help}</p>}
    </div>
  )
}

function ParamInput({ p, value, onChange }: { p: Param; value: ParamValue; onChange: (v: ParamValue) => void }) {
  const t = useT()
  const { lang } = useLang()
  const has = (k: string) => t(k) !== k
  const label = lang === 'ja' && has(`rs_pl_${p.key}`) ? t(`rs_pl_${p.key}`) : p.label ?? (has(`rs_pl_${p.key}`) ? t(`rs_pl_${p.key}`) : p.key)
  const help = lang === 'ja' && has(`rs_ph_${p.key}`) ? t(`rs_ph_${p.key}`) : p.help ?? (has(`rs_ph_${p.key}`) ? t(`rs_ph_${p.key}`) : undefined)
  if (p.type === 'int' || p.type === 'float') {
    return <NumStepper label={label} help={help} value={Number(value) || 0} min={p.min} max={p.max} unit={p.unit}
      step={p.step ?? (p.type === 'int' ? 1 : (p.max != null && p.min != null && p.max - p.min <= 10 ? 0.5 : 1))} isInt={p.type === 'int'} onChange={onChange} />
  }
  if (p.type === 'bool') return <Toggle checked={!!value} onChange={onChange} label={label} help={help} />
  if (p.type === 'choice') {
    const ch = p.choices ?? []
    return ch.length <= 4
      ? <div className="flex flex-col gap-1 py-1.5"><div className="flex flex-wrap items-center justify-between gap-2"><span className="text-sm text-fg">{label}</span>
          <Segmented size="sm" label={label} value={String(value)} onChange={onChange} options={ch.map((c) => ({ value: c, label: c }))} /></div>
          {help && <p className="text-xs text-fg-mute">{help}</p>}</div>
      : <Select label={label} help={help} value={String(value)} onChange={onChange} options={ch.map((c) => ({ value: c, label: c }))} />
  }
  if (p.type === 'multi') {
    const sel = new Set(Array.isArray(value) ? (value as (string | number)[]).map(String) : [])
    const ch = p.choices ?? []
    const toggle = (c: string) => { const s = new Set(sel); if (s.has(c)) s.delete(c); else s.add(c); onChange(ch.filter((x) => s.has(x))) }
    return (
      <fieldset className="flex flex-col gap-1.5 py-1.5">
        <legend className="mb-1 flex w-full items-center justify-between gap-2 text-sm text-fg">
          <span>{label} <span className="num text-xs text-fg-mute">({sel.size}/{ch.length})</span></span>
          <span className="flex gap-2 text-xs">
            <button type="button" className="text-accent hover:underline" onClick={() => onChange([...ch])}>{t('rs_all')}</button>
            <button type="button" className="text-fg-mute hover:underline" onClick={() => onChange([])}>{t('rs_none')}</button>
          </span>
        </legend>
        <div className="flex flex-wrap gap-1.5">
          {ch.map((c) => (
            <button key={c} type="button" aria-pressed={sel.has(c)} onClick={() => toggle(c)}
              className={cn('rounded-md border px-2 py-1 text-xs transition-colors', sel.has(c) ? 'border-accent/60 bg-accent/15 text-fg' : 'border-line text-fg-mute hover:text-fg')}>
              {sel.has(c) ? '✓ ' : ''}{c}
            </button>
          ))}
        </div>
        {help && <p className="text-xs text-fg-mute">{help}</p>}
      </fieldset>
    )
  }
  // intlist / 整数のリスト
  const list = Array.isArray(value) ? (value as (string | number)[]).join(', ') : String(value ?? '')
  return <IntList label={label} help={help ?? t('rs_intlist_help')} value={list} onChange={onChange} />
}

function IntList({ label, help, value, onChange }: { label: string; help?: string; value: string; onChange: (v: number[]) => void }) {
  const [text, setText] = useState(value)
  useEffect(() => { setText(value) }, [value])
  return <TextInput label={label} help={help} value={text}
    onChange={(s) => { setText(s); onChange(s.split(/[\s,;]+/).map((x) => parseInt(x, 10)).filter((x) => isFinite(x))) }} />
}

/* ------------------------------------------------------------- confirm dialog */
export function ConfirmDialog({ title, body, confirm, cancel, onConfirm, onCancel, danger }: {
  title: string; body: React.ReactNode; confirm: string; cancel: string; onConfirm: () => void; onCancel: () => void; danger?: boolean
}) {
  const boxRef = useRef<HTMLDivElement>(null)
  useEffect(() => {
    boxRef.current?.querySelector<HTMLButtonElement>('button[data-cancel]')?.focus()
    const k = (e: KeyboardEvent) => { if (e.key === 'Escape') onCancel() }
    window.addEventListener('keydown', k)
    return () => window.removeEventListener('keydown', k)
  }, [onCancel])
  return (
    <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/70 p-4" onClick={onCancel}>
      <div ref={boxRef} role="alertdialog" aria-modal aria-labelledby="rs-confirm-title" className="flex w-full max-w-lg flex-col gap-4 rounded-xl border border-line-strong bg-card p-5 shadow-[var(--shadow-card)]"
        onClick={(e) => e.stopPropagation()}>
        <h2 id="rs-confirm-title" className="flex items-center gap-2 text-base font-semibold text-fg">
          <TriangleAlert className={cn('h-5 w-5', danger ? 'text-warn' : 'text-info')} aria-hidden />{title}
        </h2>
        <div className="text-sm leading-relaxed text-fg-2">{body}</div>
        <div className="flex justify-end gap-2">
          <Button data-cancel variant="secondary" onClick={onCancel}>{cancel}</Button>
          <Button variant={danger ? 'danger' : 'primary'} onClick={onConfirm}>{confirm}</Button>
        </div>
      </div>
    </div>
  )
}

/* ------------------------------------------------------------- the panel */
const TYPE_ICON: Record<string, typeof Play> = { single: PlayCircle, comparison: GitCompareArrows, multiseed: Layers }

export default function RunSetup({ study, onStarted }: { study: Study; onStarted: (id: string) => void }) {
  const t = useT()
  const firstWorld = study.worlds.find((w) => w.available)?.id ?? study.worlds[0]?.id ?? 'practice'
  const [world, setWorld] = useState(firstWorld)
  const types = (study.run_types ?? []).filter((x): x is Exclude<RunType, 'study'> => x !== 'study')
  const [type, setType] = useState<Exclude<RunType, 'study'>>(types.includes('comparison') ? 'comparison' : types[0] ?? 'single')
  // only methods that can run in the chosen world (server: method.worlds); hidden reference arms
  // (POD, B4conf) are listed but not selected by default / 選んだ世界で走れる手法だけ。参照用は既定で外す
  const runnable = (w: string) => study.methods.filter((m) => !m.worlds || m.worlds.includes(w))
  const [methods, setMethods] = useState<string[]>(runnable(firstWorld).filter((m) => !m.hidden).map((m) => m.id))
  const [params, setParams] = useState<Record<string, Record<string, ParamValue>>>(() =>
    Object.fromEntries(Object.entries(study.params).map(([w, ps]) => [w, defaults(ps)])))
  const [name, setName] = useState('')
  const [confirming, setConfirming] = useState(false)
  const [busy, setBusy] = useState(false)
  const [msg, setMsg] = useState<{ tone: 'good' | 'bad'; text: string } | null>(null)
  const res = useLoad('resources', api.resources, 30000)

  const w = study.worlds.find((x) => x.id === world)
  const ps = study.params[world] ?? []
  const pv = params[world] ?? {}
  const setP = (k: string, v: ParamValue) => setParams((all) => ({ ...all, [world]: { ...(all[world] ?? {}), [k]: v } }))
  const groupOf = (p: Param) => p.group ?? (EXPERIMENT_KEYS.has(p.key) ? 'experiment' : 'scenario')
  const scenarioPs = ps.filter((p) => groupOf(p) === 'scenario'), experimentPs = ps.filter((p) => groupOf(p) === 'experiment')

  const shown = runnable(world)
  const chosen = shown.map((m) => m.id).filter((id) => methods.includes(id))
  const est = useMemo(() => estimate(study, world, chosen, pv), [study, world, chosen, pv])
  const toggleMethod = (id: string) => {
    if (type === 'single') { setMethods([id]); return }
    setMethods((m) => (m.includes(id) ? m.filter((x) => x !== id) : [...m, id]))
  }
  const pickType = (x: Exclude<RunType, 'study'>) => {
    setType(x)
    if (x === 'single' && methods.length !== 1) setMethods([study.reference && study.methods.some((m) => m.id === study.reference) ? study.reference : study.methods[0]?.id].filter(Boolean) as string[])
  }

  const problems: string[] = []
  if (!w?.available) problems.push(t('rs_err_world'))
  if (w?.busy_reason) problems.push(t('rs_err_busy', { r: w.busy_reason }))
  if (type === 'single' && chosen.length !== 1) problems.push(t('rs_err_one'))
  if (type === 'comparison' && chosen.length < 2) problems.push(t('rs_err_two'))
  if (type === 'multiseed' && chosen.length < 1) problems.push(t('rs_err_any'))
  for (const p of ps) if ((p.type === 'multi' || p.type === 'intlist') && Array.isArray(pv[p.key]) && !(pv[p.key] as unknown[]).length)
    problems.push(t('rs_err_empty', { p: p.label ?? p.key }))
  const r = res.data
  if (r && isNum(r.mem_free_gb) && est.memGb > r.mem_free_gb) problems.push(t('rs_err_mem'))

  const start = async () => {
    setConfirming(false); setBusy(true); setMsg(null)
    try {
      const out = await api.start({ study: study.id, world, type, methods: chosen, params: pv, ...(name.trim() ? { name: name.trim() } : {}) })
      if (!out?.id) throw new Error((out as { error?: string })?.error ?? 'no id')
      setMsg({ tone: 'good', text: t('rs_started', { id: out.id }) })
      onStarted(out.id)
    } catch (e) {
      setMsg({ tone: 'bad', text: t('rs_start_failed', { e: e instanceof Error ? e.message : String(e) }) })
    } finally { setBusy(false) }
  }
  const onStart = () => { if (world === 'carla') setConfirming(true); else start() }
  const blocking = problems.filter((p) => p !== t('rs_err_mem'))

  const memFrac = r && isNum(r.mem_free_gb) && r.mem_free_gb > 0 ? est.memGb / r.mem_free_gb : null
  const diskUsedFrac = r && isNum(r.disk_free_gb) && isNum(r.disk_total_gb) && r.disk_total_gb > 0 ? 1 - r.disk_free_gb / r.disk_total_gb : null
  const fmtMb = (mb: number) => (mb >= 1024 ? `${(mb / 1024).toFixed(1)} GB` : `${Math.max(1, Math.round(mb))} MB`)

  return (
    <div className="grid grid-cols-1 gap-4 xl:grid-cols-[minmax(0,1fr)_340px]">
      <div className="flex min-w-0 flex-col gap-4">
        {/* world + run type / 世界と実行の種類 */}
        <div className="flex flex-wrap items-center gap-3">
          <span className="text-sm text-fg-mute">{t('rs_world')}</span>
          <div role="radiogroup" aria-label={t('rs_world')} className="inline-flex flex-wrap gap-1 rounded-lg border border-line bg-surface p-1">
            {study.worlds.map((x) => (
              <button key={x.id} type="button" role="radio" aria-checked={x.id === world} disabled={!x.available}
                title={!x.available ? x.busy_reason ?? t('rs_err_world') : x.busy_reason ?? undefined} onClick={() => { setWorld(x.id); setMethods(runnable(x.id).filter((m) => !m.hidden).map((m) => m.id)) }}
                className={cn('h-8 rounded-md px-3 text-sm transition-colors disabled:cursor-not-allowed disabled:opacity-40',
                  x.id === world ? 'bg-accent font-semibold text-accent-ink' : 'text-fg-2 hover:bg-muted')}>
                {x.id === 'practice' ? t('rs_w_practice') : x.id === 'carla' ? t('rs_w_carla', { l: x.label }) : x.label}
                {x.busy_reason && x.available && <span className="ml-1.5 text-warn" aria-label={t('rs_busy')}>●</span>}
              </button>
            ))}
          </div>
        </div>
        {world === 'carla' && (
          <div className={cn('flex items-start gap-2 rounded-lg border px-3 py-2 text-sm', w?.busy_reason ? 'border-warn/40 bg-warn/10 text-warn' : 'border-info/40 bg-info/10 text-fg-2')} role="note">
            <TriangleAlert className="mt-0.5 h-4 w-4 shrink-0" aria-hidden />
            <span>{w?.busy_reason ? t('rs_carla_busy', { r: w.busy_reason }) : t('rs_carla_warn')}</span>
          </div>
        )}
        <div role="radiogroup" aria-label={t('rs_type')} className="grid grid-cols-1 gap-3 md:grid-cols-3">
          {(['single', 'comparison', 'multiseed'] as const).map((x) => {
            const Icon = TYPE_ICON[x], on = type === x, ok = types.includes(x)
            return (
              <button key={x} type="button" role="radio" aria-checked={on} disabled={!ok} onClick={() => pickType(x)}
                className={cn('flex items-start gap-3 rounded-xl border p-4 text-left transition-colors disabled:cursor-not-allowed disabled:opacity-40',
                  on ? 'border-accent bg-accent/10 shadow-[0_0_0_1px_var(--color-accent)]' : 'border-line bg-card-2/50 hover:border-line-strong')}>
                <span className={cn('grid h-10 w-10 shrink-0 place-items-center rounded-lg', on ? 'bg-accent text-accent-ink' : 'bg-muted text-fg-2')}><Icon className="h-5 w-5" aria-hidden /></span>
                <span className="min-w-0">
                  <span className="block text-base font-semibold text-fg">{t(`rs_t_${x}`)}</span>
                  <span className="block text-xs text-fg-mute">{t(`rs_t_${x}_sub`)}</span>
                </span>
              </button>
            )
          })}
        </div>

        <div className="grid grid-cols-1 gap-4 lg:grid-cols-2">
          <fieldset className="flex flex-col rounded-xl border border-line bg-card/60 p-4">
            <legend className="px-1 text-[11px] font-semibold uppercase tracking-[0.12em] text-fg-mute">{t('rs_g_scenario')}</legend>
            {scenarioPs.length ? scenarioPs.map((p) => <ParamInput key={p.key} p={p} value={pv[p.key]} onChange={(v) => setP(p.key, v)} />)
              : <p className="py-2 text-xs text-fg-mute">{t('rs_no_params')}</p>}
          </fieldset>
          <fieldset className="flex flex-col rounded-xl border border-line bg-card/60 p-4">
            <legend className="px-1 text-[11px] font-semibold uppercase tracking-[0.12em] text-fg-mute">{t('rs_g_experiment')}</legend>
            {experimentPs.map((p) => <ParamInput key={p.key} p={p} value={pv[p.key]} onChange={(v) => setP(p.key, v)} />)}
            <TextInput label={t('rs_name')} value={name} onChange={setName} placeholder={t('rs_name_ph')} help={t('rs_name_help')} />
          </fieldset>
        </div>

        <fieldset className="flex flex-col gap-2 rounded-xl border border-line bg-card/60 p-4">
          <legend className="px-1 text-[11px] font-semibold uppercase tracking-[0.12em] text-fg-mute">{type === 'single' ? t('rs_g_method_one') : t('rs_g_methods')}</legend>
          {type !== 'single' && (
            <div className="flex gap-3 text-xs">
              <button type="button" className="text-accent hover:underline" onClick={() => setMethods(shown.filter((m) => !m.hidden).map((m) => m.id))}>{t('rs_select_all')}</button>
              <button type="button" className="text-fg-mute hover:underline" onClick={() => setMethods([])}>{t('rs_select_none')}</button>
              <span className="num text-fg-mute">{t('rs_n_selected', { n: chosen.length, t: shown.length })}</span>
            </div>
          )}
          <div className="grid grid-cols-1 gap-2 md:grid-cols-2">
            {shown.map((m, i) => {
              const on = chosen.includes(m.id)
              return (
                <label key={m.id} className={cn('flex cursor-pointer items-start gap-3 rounded-lg border p-3 transition-colors', on ? 'border-accent/50 bg-accent/5' : 'border-line hover:border-line-strong')}>
                  <input type={type === 'single' ? 'radio' : 'checkbox'} name="rs-method" checked={on} onChange={() => toggleMethod(m.id)}
                    className="mt-1 h-4 w-4 shrink-0 accent-[var(--color-accent)]" />
                  <span className="min-w-0">
                    <span className="flex flex-wrap items-center gap-2 text-sm font-medium text-fg">
                      <i className="h-3 w-3 rounded-sm" style={{ background: methodColor(m, i) }} aria-hidden />
                      <span className="num">{m.id}</span><span className="text-fg-2">{m.name}</span>
                      {m.id === study.reference && <Badge tone="neutral">{t('rs_reference')}</Badge>}
                    </span>
                    <span className="block text-xs text-fg-mute">
                      {m.desc ?? (m.learned ? t('rs_m_learned') : t('rs_m_rule'))}
                      {isNum(est.perMethod[m.id]) && on && <> · <span className="num">{t('rs_m_sims', { n: est.perMethod[m.id] })}</span></>}
                    </span>
                  </span>
                </label>
              )
            })}
          </div>
        </fieldset>
      </div>

      {/* This run / この実行 */}
      <aside className="flex flex-col gap-4 rounded-xl border border-line bg-card/80 p-4 shadow-[var(--shadow-card)] xl:sticky xl:top-4 xl:self-start" aria-label={t('rs_this_run')}>
        <h3 className="text-[11px] font-semibold uppercase tracking-[0.12em] text-fg-mute">{t('rs_this_run')}</h3>
        <div className="flex items-baseline gap-2">
          <Cpu className="h-4 w-4 self-center text-fg-mute" aria-hidden />
          <span className="text-sm text-fg-mute">{t('rs_sims')}</span>
          <span className="num ml-auto text-3xl font-semibold text-fg">{est.sims.toLocaleString()}</span>
        </div>
        <p className="-mt-3 text-right text-[11px] text-fg-mute">{t('rs_sims_formula', { m: chosen.length })}</p>
        <div className="flex items-baseline gap-2">
          <Clock className="h-4 w-4 self-center text-fg-mute" aria-hidden />
          <span className="text-sm text-fg-mute">{t('rs_takes')}</span>
          <span className="num ml-auto text-xl font-semibold text-fg">{est.sims ? fmtSecs(est.seconds) : '–'}</span>
        </div>
        <p className="-mt-3 text-right text-[11px] text-fg-mute">{world === 'carla' ? t('rs_takes_carla') : study.cost?.[world] ? t('rs_takes_cost') : t('rs_takes_rough')}</p>
        <div className="flex flex-col gap-1.5">
          <div className="flex items-baseline gap-2">
            <MemoryStick className="h-4 w-4 self-center text-fg-mute" aria-hidden />
            <span className="text-sm text-fg-mute">{t('rs_mem')}</span>
            <span className="num ml-auto text-sm text-fg">{est.memGb.toFixed(1)} GB</span>
          </div>
          {memFrac != null ? <>
            <Bar value={memFrac} tone={memFrac > 1 ? 'bad' : memFrac > 0.7 ? 'warn' : 'good'} label={t('rs_mem')} />
            <span className="num text-right text-[11px] text-fg-mute">{t('rs_of_free', { v: r!.mem_free_gb!.toFixed(1) + ' GB' })}</span>
          </> : <span className="text-right text-[11px] text-fg-mute">{t('rs_res_unknown')}</span>}
        </div>
        <div className="flex flex-col gap-1.5">
          <div className="flex items-baseline gap-2">
            <HardDrive className="h-4 w-4 self-center text-fg-mute" aria-hidden />
            <span className="text-sm text-fg-mute">{t('rs_disk')}</span>
            <span className="num ml-auto text-sm text-fg">{fmtMb(est.diskMb)}</span>
          </div>
          {diskUsedFrac != null ? <>
            <Bar value={diskUsedFrac} tone={diskUsedFrac > 0.9 ? 'bad' : diskUsedFrac > 0.75 ? 'warn' : 'info'} label={t('rs_disk')} />
            <span className="num text-right text-[11px] text-fg-mute">{t('rs_disk_free', { f: `${Math.round(r!.disk_free_gb!)} GB`, t: `${Math.round(r!.disk_total_gb!)} GB` })}</span>
          </> : <span className="text-right text-[11px] text-fg-mute">{t('rs_res_unknown')}</span>}
        </div>
        {problems.length > 0 && (
          <ul className="flex flex-col gap-1 text-xs text-warn" aria-live="polite">
            {problems.map((p) => <li key={p} className="flex gap-1.5"><span aria-hidden>•</span>{p}</li>)}
          </ul>
        )}
        <Button size="lg" busy={busy} disabled={blocking.length > 0} onClick={onStart}
          className="w-full border-warn bg-warn font-semibold text-bg hover:bg-warn/90">
          <Play className="h-4 w-4" aria-hidden />{t(world === 'carla' ? 'rs_start_carla' : `rs_start_${type}`)}
        </Button>
        {msg && <p role="status" className={cn('text-xs', msg.tone === 'good' ? 'text-accent' : 'text-danger')}>{msg.text}</p>}
      </aside>

      {confirming && (
        <ConfirmDialog danger title={t('rs_confirm_title')} confirm={t('rs_confirm_go')} cancel={t('rs_cancel')}
          body={<><p>{t('rs_confirm_body')}</p><p className="mt-2 num text-fg-mute">{t('rs_confirm_est', { n: est.sims, t: fmtSecs(est.seconds) })}</p></>}
          onCancel={() => setConfirming(false)} onConfirm={start} />
      )}
    </div>
  )
}
