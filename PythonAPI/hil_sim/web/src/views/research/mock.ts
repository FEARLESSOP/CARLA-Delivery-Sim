// Mock answers for the research page (?mock=1): two studies, a few runs of every type (one
// running), replications with paired structure. Only loaded in mock mode (dynamic import).
// 研究ページの模擬データ（?mock=1 のときだけ読み込む）。
import { C } from '@/lib/colors'
import { bonferroni, paired, summarize, values } from './stats'
import type { Replication, Resources, RunDetail, RunEntry, Study } from './types'

const P1_SCEN = ['S1_normal', 'S2_rush_hour', 'S3_pod_delay', 'S4_station_outage', 'S5_high_wind', 'S6_burst_returns', 'S7_unseen_customers']

const STUDIES: Study[] = [
  {
    id: 'paper1', title: 'Paper 1: drone recovery decisions', short: 'Drone recovery', reference: 'B0',
    training_url: '/rl/paper1/data',
    methods: [
      { id: 'B0', name: 'Nearest feasible + queue score (rule)', learned: false, color: C.mute, desc: 'Hand-written rule: nearest reachable pad, queue penalty.' },
      { id: 'B1', name: 'PPO', learned: true, color: C.s2, desc: 'Plain PPO on the flat observation.' },
      { id: 'B2', name: 'Maskable PPO', learned: true, color: C.s1, desc: 'PPO with infeasible actions masked.' },
      { id: 'B3', name: 'Maskable PPO + forecast', learned: true, color: C.s3, desc: 'B2 plus the pod arrival forecast.' },
      { id: 'B4', name: 'FA-RAMPPO (proposed)', learned: true, color: C.accent, desc: 'Forecast-aware recurrent attention masked PPO.' },
      { id: 'B5', name: 'Rollout planner (no network)', learned: false, color: C.violet, desc: 'Look-ahead search on the simulator, slow.' },
    ],
    worlds: [{ id: 'practice', label: 'Practice world', available: true },
      { id: 'carla', label: 'CARLA (OitaKosen)', available: true, busy_reason: 'Experiment unit p1-carla-all is running (overnight batch).' }],
    run_types: ['single', 'comparison', 'multiseed'],
    params: {
      practice: [
        { key: 'seeds', label: 'Test days per scenario', type: 'int', min: 1, max: 30, default: 30, help: 'Each test day is 3 simulated hours of orders.', group: 'experiment' },
        { key: 'scenarios', label: 'Scenarios', type: 'multi', choices: P1_SCEN, default: P1_SCEN, group: 'scenario', help: 'Traffic and weather situations; every method sees the same days.' },
        { key: 'world_version', label: 'World version', type: 'choice', choices: ['v2', 'v1'], default: 'v2', group: 'scenario', help: 'v2 = main experiment, v1 = supporting result.' },
        { key: 'train_seeds', label: 'Training seeds', type: 'multi', choices: ['0', '1', '2'], default: ['0', '1', '2'], group: 'experiment', help: 'Checkpoints of the learned methods.' },
        { key: 'workers', label: 'Seeds at the same time', type: 'int', min: 1, max: 8, default: 6, group: 'experiment', help: 'Worker processes (at most 8).' },
        { key: 'first_seed', label: 'First seed number', type: 'int', min: 0, max: 10000, default: 1000, group: 'experiment', help: 'Test days use seeds from here on.' },
        { key: 'min_free_mem_gb', label: 'Pause below free memory', type: 'float', min: 2, max: 32, step: 1, default: 8, unit: 'GB', group: 'experiment', help: 'Workers wait while free memory is lower.' },
      ],
      carla: [
        { key: 'order_seeds', label: 'Order seeds', type: 'intlist', default: [7, 8, 9, 10], group: 'experiment', help: 'One CARLA run per order seed and method.' },
        { key: 'sim_minutes', label: 'Simulated minutes', type: 'float', min: 5, max: 120, step: 5, default: 45, unit: 'min', group: 'scenario', help: 'Length of each run in simulated time.' },
        { key: 'speed', label: 'Simulation speed', type: 'float', min: 1, max: 4, step: 0.5, default: 2, unit: '×', group: 'scenario', help: 'Faster than real time; 4× may drop frames.' },
      ],
    },
    metrics: [
      { key: 'ontime30_per_h', label: 'On-time parcels (<= 30 min)', unit: '/h', better: 'higher', digits: 2 },
      { key: 'delivered_per_h', label: 'Delivered parcels', unit: '/h', better: 'higher', digits: 2 },
      { key: 'ready_time_mean_s', label: 'Drone ready time', unit: 's', better: 'lower', digits: 0 },
      { key: 'recovery_failure_rate', label: 'Recovery failure rate', unit: '', better: 'lower', digits: 3 },
      { key: 'crashes', label: 'Crashes per day', unit: '', better: 'lower', digits: 2 },
    ],
    cost: { practice: { B0: { s_per_rep: 2, mem_gb: 0.5 }, B1: { s_per_rep: 2, mem_gb: 0.7 }, B2: { s_per_rep: 2, mem_gb: 0.7 },
      B3: { s_per_rep: 2, mem_gb: 0.7 }, B4: { s_per_rep: 25, mem_gb: 1.1 }, B5: { s_per_rep: 100, mem_gb: 1.6 } } },
  },
  {
    id: 'paper2', title: 'Paper 2: porter-bot sidewalk routing', short: 'Porter routing', reference: 'P0',
    methods: [
      { id: 'P0', name: 'Shortest sidewalk path (rule)', learned: false, color: C.mute },
      { id: 'P1', name: 'PPO goal-only', learned: true, color: C.s1 },
      { id: 'P2', name: 'Porter v3 (proposed)', learned: true, color: C.accent },
    ],
    worlds: [{ id: 'practice', label: 'Practice world', available: true }, { id: 'carla', label: 'CARLA (Sakuragaoka)', available: false, busy_reason: 'Bridge not ready for Paper 2 yet.' }],
    params: { practice: [
      { key: 'seeds', label: 'Trips per method', type: 'int', min: 5, max: 200, default: 50, step: 5 },
      { key: 'map', label: 'Map', type: 'choice', choices: ['SakuragaokaV2', 'OitaKosen'], default: 'SakuragaokaV2' },
      { key: 'workers', label: 'Trips at the same time', type: 'int', min: 1, max: 8, default: 4 },
    ] },
    metrics: [
      { key: 'success', label: 'Door reached', unit: '', better: 'higher', digits: 3 },
      { key: 'time_s', label: 'Trip time', unit: 's', better: 'lower', digits: 0 },
      { key: 'hit_pedestrian', label: 'Pedestrian contacts', unit: '', better: 'lower', digits: 2 },
    ],
  },
]

function rng(seed: string) {
  let h = 1779033703 ^ seed.length
  for (let i = 0; i < seed.length; i++) { h = Math.imul(h ^ seed.charCodeAt(i), 3432918353); h = (h << 13) | (h >>> 19) }
  return () => { h = Math.imul(h ^ (h >>> 16), 2246822507); h = Math.imul(h ^ (h >>> 13), 3266489909); h ^= h >>> 16; return (h >>> 0) / 4294967296 }
}
const gauss = (r: () => number) => Math.sqrt(-2 * Math.log(r() + 1e-12)) * Math.cos(2 * Math.PI * r())

const now = () => Date.now() / 1000
const T0 = now()
type MockRun = RunEntry & { scen: string[]; reps: number; startAt?: number; dur?: number }
const RUNS: MockRun[] = [
  { id: 'study_paper1_v2', study: 'paper1', name: 'Published study data (v2, 30 days × 3 seeds)', type: 'study', world: 'practice', methods: ['B0', 'B1', 'B2', 'B3', 'B4', 'B5'], seeds: 30, status: 'done', progress: 1, created: T0 - 86400 * 9, updated: T0 - 86400 * 6, size_bytes: 48_200_000, scen: P1_SCEN, reps: 12, read_only: true },
  { id: 'multiseed_20261130_221500_carla_all', study: 'paper1', name: 'Overnight CARLA batch (all methods)', type: 'multiseed', world: 'carla', methods: ['B0', 'B1', 'B2', 'B3', 'B4', 'B5'], seeds: 4, status: 'running', progress: 0.62, eta_s: 3 * 3600 + 1200, created: T0 - 8 * 3600, updated: T0 - 40, size_bytes: 2_140_000_000, scen: ['carla'], reps: 3 },
  { id: 'comparison_20261128_101010_practice_all', study: 'paper1', name: 'All methods, S1 + S2, 5 days', type: 'comparison', world: 'practice', methods: ['B0', 'B1', 'B2', 'B3', 'B4', 'B5'], seeds: 5, status: 'done', progress: 1, created: T0 - 86400 * 3, updated: T0 - 86400 * 3 + 2400, size_bytes: 9_800_000, scen: P1_SCEN.slice(0, 2), reps: 5 },
  { id: 'multiseed_20261126_090000_practice_B0-B4', study: 'paper1', name: 'B4 vs rule, 30 days', type: 'multiseed', world: 'practice', methods: ['B0', 'B4'], seeds: 30, status: 'done', progress: 1, created: T0 - 86400 * 5, updated: T0 - 86400 * 5 + 5000, size_bytes: 21_400_000, scen: P1_SCEN, reps: 30 },
  { id: 'single_20261125_150000_practice_B5', study: 'paper1', name: 'B5 single check', type: 'single', world: 'practice', methods: ['B5'], seeds: 3, status: 'failed', progress: 0.4, created: T0 - 86400 * 6, updated: T0 - 86400 * 6 + 600, size_bytes: 310_000, scen: ['S1_normal'], reps: 3 },
  { id: 'study_paper2', study: 'paper2', name: 'Published porter evaluation', type: 'study', world: 'practice', methods: ['P0', 'P1', 'P2'], seeds: 50, status: 'done', progress: 1, created: T0 - 86400 * 4, updated: T0 - 86400 * 4, size_bytes: 3_200_000, scen: ['SakuragaokaV2'], reps: 50, read_only: true },
]

function live(r: MockRun): MockRun {
  if (r.startAt == null || !r.dur) return r
  const p = Math.min(1, (now() - r.startAt) / r.dur)
  return { ...r, progress: p, status: p >= 1 ? 'done' : p > 0.92 ? 'exporting' : 'running', eta_s: Math.max(0, r.dur * (1 - p)), updated: now(), size_bytes: Math.round(p * 4_000_000) }
}

const strip = (r: MockRun): RunEntry => { const { scen: _s, reps: _r, startAt: _a, dur: _d, ...e } = live(r); void _s; void _r; void _a; void _d; return e }

export const mockStudies = (): Study[] => STUDIES
export const mockRuns = (study: string): RunEntry[] => RUNS.filter((r) => r.study === study).map(strip).sort((a, b) => (b.created ?? 0) - (a.created ?? 0))
export const mockResources = (): Resources => ({ mem_total_gb: 64, mem_free_gb: 27.5, disk_total_gb: 1863, disk_free_gb: 512 })

const BASE: Record<string, Record<string, number>> = {
  B0: { ontime30_per_h: 19.4, delivered_per_h: 21.1, ready_time_mean_s: 299, recovery_failure_rate: 0.015, crashes: 1.0 },
  B1: { ontime30_per_h: 17.9, delivered_per_h: 20.2, ready_time_mean_s: 330, recovery_failure_rate: 0.04, crashes: 1.4 },
  B2: { ontime30_per_h: 19.9, delivered_per_h: 21.4, ready_time_mean_s: 280, recovery_failure_rate: 0.018, crashes: 0.9 },
  B3: { ontime30_per_h: 20.3, delivered_per_h: 21.7, ready_time_mean_s: 268, recovery_failure_rate: 0.016, crashes: 0.9 },
  B4: { ontime30_per_h: 21.2, delivered_per_h: 22.3, ready_time_mean_s: 241, recovery_failure_rate: 0.012, crashes: 0.7 },
  B5: { ontime30_per_h: 20.9, delivered_per_h: 22.0, ready_time_mean_s: 250, recovery_failure_rate: 0.013, crashes: 0.8 },
  P0: { success: 0.71, time_s: 412, hit_pedestrian: 0.3 },
  P1: { success: 0.78, time_s: 380, hit_pedestrian: 0.45 },
  P2: { success: 0.9, time_s: 355, hit_pedestrian: 0.12 },
}

function replications(r: MockRun): Record<string, Replication[]> {
  const out: Record<string, Replication[]> = {}
  const shared = rng(r.id + '|shared')
  const dayFx = r.scen.map(() => Array.from({ length: r.reps }, () => gauss(shared)))
  const done = r.status === 'running' ? Math.max(1, Math.floor(r.reps * (r.progress ?? 0.5))) : r.reps
  for (const m of r.methods) {
    const g = rng(r.id + m)
    const rows: Replication[] = []
    r.scen.forEach((s, si) => {
      for (let k = 0; k < done; k++) {
        const row: Replication = { replication: k + 1, scenario: s }
        for (const [key, b] of Object.entries(BASE[m] ?? {})) {
          const scale = Math.abs(b) * 0.08 || 0.05, sfx = (si - 2) * 0.04 * b
          let v = b + sfx + dayFx[si][k] * scale + gauss(g) * scale * 0.5
          if (key === 'success' || key.endsWith('rate')) v = Math.max(0, Math.min(1, v))
          if (key === 'crashes' || key === 'hit_pedestrian') v = Math.max(0, Math.round(v * 2) / 2)
          row[key] = +v.toFixed(4)
        }
        rows.push(row)
      }
    })
    out[m] = rows
  }
  return out
}

export function mockRun(id: string): RunDetail {
  const raw = RUNS.find((x) => x.id === id)
  if (!raw) throw new Error(`mock: no run ${id}`)
  const r = live(raw)
  const st = STUDIES.find((s) => s.id === r.study)!
  const reps = replications(r)
  const detail: RunDetail = {
    ...strip(raw), replications: reps,
    log_tail: [`[run_job] study=${r.study} world=${r.world} type=${r.type}`, `[run_job] methods ${r.methods.join(', ')}`,
      ...r.methods.map((m, i) => `[eval] ${m}: ${Math.round(Math.max(0, Math.min(1, (r.progress ?? 1) * r.methods.length - i)) * 100)} %`),
      r.status === 'failed' ? 'Traceback (most recent call last):\n  File "evaluate.py", line 212\nMemoryError: worker 3 exceeded MemoryMax' : '[run_job] ok'],
    figures: r.status === 'done' ? [{ name: 'bars', title: 'Main metric with 95 % CI', file: 'figures/bars.png' }, { name: 'forest', title: 'Paired differences vs B0', file: 'figures/forest.png' }] : [],
    report: r.status === 'done' ? { tex: 'report/report.tex', files: ['report/report.tex', 'report/fig_bars.eps'] } : null,
    params: { seeds: r.seeds ?? 0 },
  }
  // the published data comes with the server's summary and paired rows; the other runs exercise the page's own statistics
  // 公開データはサーバの集計付き、他の実行はページ側の統計を使う
  if (r.type === 'study') {
    detail.summary = Object.fromEntries(r.methods.map((m) => [m, Object.fromEntries(st.metrics.map((mt) => {
      const s = summarize(values(reps[m], mt.key)); return [mt.key, { mean: s.mean, ci95: s.ci95, n: s.n }]
    }))]))
    const ref = st.reference ?? r.methods[0]
    detail.paired = st.metrics.flatMap((mt) => bonferroni(r.methods.filter((m) => m !== ref).map((m) => paired(reps[m], reps[ref], mt.key, m, ref))))
  }
  return detail
}

export function mockStart(body: { study: string; world: string; type: string; methods: string[]; params: Record<string, unknown>; name?: string }) {
  if (body.world === 'carla' && STUDIES.find((s) => s.id === body.study)?.worlds.find((w) => w.id === 'carla')?.busy_reason)
    throw new Error('CARLA is busy: experiment unit p1-carla-all is running')
  const stamp = new Date().toISOString().replace(/[-:T]/g, '').slice(0, 15).replace(/^(\d{8})/, '$1_')
  const id = `${body.type}_${stamp}_${body.world}_${body.methods.join('-')}`
  const sc = body.params.scenarios
  RUNS.push({ id, study: body.study, name: body.name || id, type: body.type as RunEntry['type'], world: body.world, methods: body.methods,
    seeds: Number(body.params.seeds) || 3, status: 'queued', progress: 0, created: now(), updated: now(), size_bytes: 0,
    scen: Array.isArray(sc) && sc.length ? (sc as string[]).slice(0, 3) : ['S1_normal'], reps: 4, startAt: now(), dur: 40 })
  return { id, dir: `rl_delivery/research/runs_ui/${body.study}/${id}` }
}

export function mockStop(id: string) {
  const r = RUNS.find((x) => x.id === id)
  if (r) { const l = live(r); Object.assign(r, { status: 'stopped', progress: l.progress, startAt: undefined, dur: undefined }) }
}

export function mockTraining(): Record<string, Record<string, number | null>[]> {
  const out: Record<string, Record<string, number | null>[]> = {}
  for (const m of ['B1', 'B2', 'B3', 'B4']) for (const s of ['0', '1', '2']) {
    const g = rng(m + s), top = BASE[m].ontime30_per_h
    out[`v2|${m}|${s}`] = Array.from({ length: 20 }, (_, i) => ({ steps: (i + 1) * 30000,
      val_ontime30_per_h: +(top - (top * 0.35) * Math.exp(-i / 5) + gauss(g) * 0.3).toFixed(3),
      val_ready_mean_s: +(BASE[m].ready_time_mean_s + 120 * Math.exp(-i / 5) + gauss(g) * 6).toFixed(1) }))
  }
  return out
}
