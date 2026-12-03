// Types of the research-runs routes (docs/RESEARCH_RUNS.md) and loose readers that tolerate
// fields the server does not send yet (the "Requested by the page" section of that file).
// 研究実行 API の型と、まだ無い項目にも耐える読み取り関数

export type WorldId = string
export type RunType = 'single' | 'comparison' | 'multiseed' | 'study'
export type RunStatus = 'queued' | 'running' | 'exporting' | 'done' | 'failed' | 'stopped'

export interface Method { id: string; name: string; learned: boolean; color?: string; desc?: string; worlds?: string[]; hidden?: boolean; note?: string }
export interface World { id: WorldId; label: string; available: boolean; busy_reason?: string | null }
export type ParamType = 'int' | 'float' | 'multi' | 'choice' | 'intlist' | 'bool'
export type ParamValue = number | string | boolean | string[] | number[]
export interface Param {
  key: string; label?: string; type: ParamType; min?: number; max?: number; step?: number
  choices?: string[]; default: ParamValue; help?: string; group?: 'scenario' | 'experiment'; unit?: string
}
export interface Metric { key: string; label: string; unit?: string; better?: 'higher' | 'lower'; digits?: number }
/** requested: per world, per method cost of one replication / 1 反復あたりの費用（要求項目） */
export interface MethodCost { s_per_rep?: number; mem_gb?: number; disk_mb?: number }
export interface Study {
  id: string; title: string; short?: string; methods: Method[]; reference?: string; worlds: World[]
  run_types?: RunType[]; params: Record<WorldId, Param[]>; metrics: Metric[]
  cost?: Record<WorldId, Record<string, MethodCost>>
  /** requested: dashboard data route with training curves, e.g. /rl/paper1/data / 学習曲線のルート */
  training_url?: string
}

export interface RunEntry {
  id: string; study: string; name: string; type: RunType; world: WorldId; methods: string[]
  seeds?: number | null; seeds_detail?: string; status: RunStatus; progress?: number | null; eta_s?: number | null
  created?: number | null; updated?: number | null; size_bytes?: number | null; sim_time_s?: number | null
  read_only?: boolean
}

export interface SummaryCell { mean: number | null; ci95?: number | [number, number] | null; n?: number | null }
export interface PairedRow {
  a: string; b: string; metric: string; scenario?: string | null
  diff: number | null; ci95?: number | [number, number] | null
  p_t?: number | null; p_wilcoxon?: number | null; p_bonferroni?: number | null; n?: number | null
}
export interface Replication { replication: number | string; scenario?: string | null; [metric: string]: number | string | null | undefined }
export interface Figure { name: string; title?: string; file: string }
export interface RunDetail extends RunEntry {
  log_tail?: string | string[]; summary?: Record<string, Record<string, SummaryCell>>
  paired?: PairedRow[]; replications?: Record<string, Replication[]>
  figures?: Figure[]; report?: { tex?: string; files?: string[] } | null
  params?: Record<string, ParamValue>; error?: string
}

export interface Resources { mem_total_gb?: number; mem_free_gb?: number; disk_total_gb?: number; disk_free_gb?: number }

/* ---------------------------------------------------------------- readers */
export const isNum = (v: unknown): v is number => typeof v === 'number' && isFinite(v)

/** A 95 % interval from a half-width or a [lo, hi] pair. / 半幅か [下, 上] から区間 */
export function ciOf(mean: number | null | undefined, ci: SummaryCell['ci95']): [number, number] | null {
  if (!isNum(mean)) return null
  if (Array.isArray(ci) && isNum(ci[0]) && isNum(ci[1])) return [ci[0], ci[1]]
  if (isNum(ci)) return [mean - ci, mean + ci]
  return null
}

/** Normalise a study descriptor: defaults for every optional field. / 記述子を補完 */
export function normStudy(s: Partial<Study> & { id: string }): Study {
  return {
    id: s.id, title: s.title ?? s.id, short: s.short ?? s.title ?? s.id,
    methods: (s.methods ?? []).map((m) => ({ ...m, name: m.name ?? m.id, learned: !!m.learned })),
    reference: s.reference ?? s.methods?.[0]?.id,
    worlds: (s.worlds ?? [{ id: 'practice', label: 'Practice world', available: true }]),
    run_types: s.run_types?.length ? s.run_types : ['single', 'comparison', 'multiseed'],
    params: s.params ?? {}, metrics: s.metrics ?? [], cost: s.cost, training_url: s.training_url,
  }
}

export function normRun(r: Partial<RunEntry> & { id: string }): RunEntry {
  return {
    id: r.id, study: r.study ?? '', name: r.name ?? r.id, type: (r.type ?? 'single') as RunType, world: r.world ?? 'practice',
    methods: Array.isArray(r.methods) ? r.methods : [], seeds: typeof r.seeds === 'number' ? r.seeds : Array.isArray(r.seeds as unknown) ? (r.seeds as unknown as unknown[]).length : null, seeds_detail: typeof r.seeds_detail === 'string' ? r.seeds_detail : undefined, status: (r.status ?? 'done') as RunStatus,
    progress: r.progress ?? null, eta_s: r.eta_s ?? null, created: r.created ?? null, updated: r.updated ?? r.created ?? null,
    size_bytes: r.size_bytes ?? null, sim_time_s: r.sim_time_s ?? null, read_only: r.read_only ?? r.type === 'study',
  }
}

export const isActive = (s: RunStatus) => s === 'queued' || s === 'running' || s === 'exporting'

export function fmtBytes(b: number | null | undefined): string {
  if (!isNum(b)) return '–'
  if (b < 1024) return `${b} B`
  const u = ['KB', 'MB', 'GB', 'TB']
  let v = b / 1024, i = 0
  while (v >= 1024 && i < u.length - 1) { v /= 1024; i++ }
  return `${v.toFixed(v >= 100 ? 0 : 1)} ${u[i]}`
}

export function fmtSecs(s: number | null | undefined): string {
  if (!isNum(s)) return '–'
  if (s < 90) return `${Math.max(1, Math.round(s))} s`
  if (s < 5400) return `${Math.round(s / 60)} min`
  const h = Math.floor(s / 3600), m = Math.round((s % 3600) / 60)
  return h >= 48 ? `${(s / 86400).toFixed(1)} d` : `${h} h ${m} min`
}
