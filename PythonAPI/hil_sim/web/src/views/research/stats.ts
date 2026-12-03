// Small statistics for the analysis view: means with t-based 95 % intervals, quartiles, paired
// differences with a paired t-test and a Wilcoxon signed-rank test (normal approximation), and a
// Bonferroni correction. Used when the server sends replications but no summary / paired rows,
// or when the reader picks another reference method than the server's.
// 分析用の小さな統計：平均と t 分布の 95 % 区間、四分位、対応のある差（t 検定・Wilcoxon）、Bonferroni。

import { isNum, type PairedRow, type Replication, type SummaryCell } from './types'

/* -------- Student t distribution via the regularised incomplete beta function -------- */
function lgamma(x: number): number {
  const g = [76.18009172947146, -86.50532032941677, 24.01409824083091, -1.231739572450155, 0.1208650973866179e-2, -0.5395239384953e-5]
  let y = x
  const tmp = x + 5.5 - (x + 0.5) * Math.log(x + 5.5)
  let ser = 1.000000000190015
  for (const c of g) ser += c / ++y
  return -tmp + Math.log((2.5066282746310005 * ser) / x)
}

function betacf(a: number, b: number, x: number): number {
  const MAXIT = 200, EPS = 3e-12, FPMIN = 1e-300
  const qab = a + b, qap = a + 1, qam = a - 1
  let c = 1, d = 1 - (qab * x) / qap
  if (Math.abs(d) < FPMIN) d = FPMIN
  d = 1 / d
  let h = d
  for (let m = 1; m <= MAXIT; m++) {
    const m2 = 2 * m
    let aa = (m * (b - m) * x) / ((qam + m2) * (a + m2))
    d = 1 + aa * d; if (Math.abs(d) < FPMIN) d = FPMIN
    c = 1 + aa / c; if (Math.abs(c) < FPMIN) c = FPMIN
    d = 1 / d; h *= d * c
    aa = (-(a + m) * (qab + m) * x) / ((a + m2) * (qap + m2))
    d = 1 + aa * d; if (Math.abs(d) < FPMIN) d = FPMIN
    c = 1 + aa / c; if (Math.abs(c) < FPMIN) c = FPMIN
    d = 1 / d
    const del = d * c
    h *= del
    if (Math.abs(del - 1) < EPS) break
  }
  return h
}

function ibeta(a: number, b: number, x: number): number {
  if (x <= 0) return 0
  if (x >= 1) return 1
  const bt = Math.exp(lgamma(a + b) - lgamma(a) - lgamma(b) + a * Math.log(x) + b * Math.log(1 - x))
  return x < (a + 1) / (a + b + 2) ? (bt * betacf(a, b, x)) / a : 1 - (bt * betacf(b, a, 1 - x)) / b
}

/** two-sided p of a t statistic with ``df`` degrees of freedom / t 統計量の両側 p 値 */
export function pT(t: number, df: number): number {
  if (!isFinite(t)) return 0
  return ibeta(df / 2, 0.5, df / (df + t * t))
}

/** t quantile for a two-sided 95 % interval / 両側 95 % の t 分位点 */
export function tCrit(df: number): number {
  if (df < 1) return NaN
  let lo = 0, hi = 50
  for (let i = 0; i < 80; i++) { const mid = (lo + hi) / 2; if (pT(mid, df) > 0.05) lo = mid; else hi = mid }
  return (lo + hi) / 2
}

const normCdf = (z: number) => {
  // Abramowitz-Stegun 7.1.26 erf / 誤差関数の近似
  const x = Math.abs(z) / Math.SQRT2, t = 1 / (1 + 0.3275911 * x)
  const y = 1 - (((((1.061405429 * t - 1.453152027) * t) + 1.421413741) * t - 0.284496736) * t + 0.254829592) * t * Math.exp(-x * x)
  return z >= 0 ? (1 + y) / 2 : (1 - y) / 2
}

/* ---------------------------------------------------------------- summaries */
export const mean = (v: number[]) => (v.length ? v.reduce((a, b) => a + b, 0) / v.length : NaN)
export function sd(v: number[]): number {
  if (v.length < 2) return NaN
  const m = mean(v)
  return Math.sqrt(v.reduce((a, b) => a + (b - m) ** 2, 0) / (v.length - 1))
}
export function quantile(sorted: number[], q: number): number {
  if (!sorted.length) return NaN
  const pos = (sorted.length - 1) * q, lo = Math.floor(pos), hi = Math.ceil(pos)
  return sorted[lo] + (sorted[hi] - sorted[lo]) * (pos - lo)
}

export function summarize(v: number[]): SummaryCell & { lo: number | null; hi: number | null } {
  const m = mean(v)
  if (!v.length) return { mean: null, n: 0, lo: null, hi: null }
  const h = v.length > 1 ? tCrit(v.length - 1) * sd(v) / Math.sqrt(v.length) : NaN
  return { mean: m, ci95: isFinite(h) ? h : null, n: v.length, lo: isFinite(h) ? m - h : null, hi: isFinite(h) ? m + h : null }
}

export interface Box { q1: number; med: number; q3: number; lo: number; hi: number; mean: number; n: number; out: number[] }
/** Tukey box: whiskers to the last point within 1.5 IQR / Tukey の箱ひげ */
export function boxOf(v: number[]): Box | null {
  if (!v.length) return null
  const s = [...v].sort((a, b) => a - b)
  const q1 = quantile(s, 0.25), med = quantile(s, 0.5), q3 = quantile(s, 0.75), iqr = q3 - q1
  const inside = s.filter((x) => x >= q1 - 1.5 * iqr && x <= q3 + 1.5 * iqr)
  return { q1, med, q3, lo: inside[0] ?? s[0], hi: inside[inside.length - 1] ?? s[s.length - 1], mean: mean(s), n: s.length,
    out: s.filter((x) => x < q1 - 1.5 * iqr || x > q3 + 1.5 * iqr) }
}

/** metric values of one method, optionally one scenario / 1 手法の値 */
export function values(reps: Replication[] | undefined, metric: string, scenario?: string | null): number[] {
  return (reps ?? []).filter((r) => !scenario || r.scenario === scenario).map((r) => Number(r[metric])).filter((x) => isFinite(x))
}

const repKey = (r: Replication) => `${r.scenario ?? ''}|${r.replication}`

/** Wilcoxon signed-rank, two-sided, normal approximation with tie correction / Wilcoxon 符号順位検定 */
export function wilcoxon(d: number[]): number | null {
  const nz = d.filter((x) => x !== 0)
  const n = nz.length
  if (n < 2) return null
  const abs = nz.map((x, i) => ({ a: Math.abs(x), s: Math.sign(x), i })).sort((p, q) => p.a - q.a)
  const ranks = new Array<number>(n)
  let tie = 0
  for (let i = 0; i < n;) {
    let j = i
    while (j + 1 < n && abs[j + 1].a === abs[i].a) j++
    const r = (i + j) / 2 + 1, t = j - i + 1
    for (let k = i; k <= j; k++) ranks[k] = r
    tie += t * t * t - t
    i = j + 1
  }
  let wPlus = 0
  abs.forEach((p, k) => { if (p.s > 0) wPlus += ranks[k] })
  const mu = (n * (n + 1)) / 4, sigma = Math.sqrt((n * (n + 1) * (2 * n + 1)) / 24 - tie / 48)
  if (!(sigma > 0)) return null
  const z = (wPlus - mu - Math.sign(wPlus - mu) * 0.5) / sigma
  return 2 * (1 - normCdf(Math.abs(z)))
}

/** paired difference a − b over the replications both have / 対応のある差 a − b */
export function paired(a: Replication[] | undefined, b: Replication[] | undefined, metric: string, aId: string, bId: string, scenario?: string | null): PairedRow {
  const bm = new Map<string, number>()
  for (const r of b ?? []) { const v = Number(r[metric]); if ((!scenario || r.scenario === scenario) && isFinite(v)) bm.set(repKey(r), v) }
  const d: number[] = []
  for (const r of a ?? []) {
    const v = Number(r[metric]), w = bm.get(repKey(r))
    if ((!scenario || r.scenario === scenario) && isFinite(v) && w != null) d.push(v - w)
  }
  const n = d.length, m = mean(d), s = sd(d)
  const se = s / Math.sqrt(n), tc = n > 1 ? tCrit(n - 1) : NaN
  const t = se > 0 ? m / se : m === 0 ? 0 : Infinity
  return { a: aId, b: bId, metric, scenario: scenario ?? null, diff: n ? m : null,
    ci95: n > 1 && isFinite(tc * se) ? [m - tc * se, m + tc * se] : null,
    p_t: n > 1 ? pT(t, n - 1) : null, p_wilcoxon: wilcoxon(d), p_bonferroni: null, n }
}

/** Bonferroni over a family of rows (p_t × family size, capped at 1) / Bonferroni 補正 */
export function bonferroni(rows: PairedRow[]): PairedRow[] {
  const k = rows.length
  return rows.map((r) => ({ ...r, p_bonferroni: r.p_bonferroni ?? (isNum(r.p_t) ? Math.min(1, r.p_t * k) : null) }))
}

export const fmtP = (p: number | null | undefined) =>
  !isNum(p) ? '–' : p < 0.001 ? '< 0.001' : p.toFixed(3)
