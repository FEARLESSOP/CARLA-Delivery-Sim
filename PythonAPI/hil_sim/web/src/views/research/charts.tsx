// Charts of the research analysis view that the paper pages do not have: bars with 95 % interval
// whiskers, and box plots over replications with every value as a dot and the mean as a diamond.
// Same look and pointer behaviour as views/paper1/charts.tsx (shared helpers come from there).
// 研究の分析図：95 % 区間付きの棒、反復ごとの箱ひげ図（点と平均のひし形）。
import { useState } from 'react'
import { C, FONT_MONO, FONT_SANS } from '@/lib/colors'
import { Tip, fmtN, niceTicks, rel, useWidth, type TipState } from '../paper1/charts'
import type { Box } from './stats'

const fin = (v: number | null | undefined): v is number => v != null && isFinite(v)

export interface CIRow { key: string; label: string; color: string; mean: number | null; lo: number | null; hi: number | null; n?: number | null; best?: boolean; note?: string }

/** Horizontal bars (mean) with 95 % whiskers; the axis starts at 0 when every value is positive. */
export function CIBars({ rows, unit, digits = 2, aria, ciText, labelWidth = 120 }: {
  rows: CIRow[]; unit: string; digits?: number; aria: string; ciText: string; labelWidth?: number
}) {
  const [ref, w] = useWidth<HTMLDivElement>()
  const [hi, setHi] = useState<number | null>(null)
  const [tip, setTip] = useState<TipState | null>(null)
  const vals = rows.flatMap((r) => [r.mean, r.lo, r.hi]).filter(fin)
  const mn = Math.min(0, ...vals), mx = Math.max(0, ...vals)
  const ticks = niceTicks(mn, mx === mn ? mn + 1 : mx, w < 420 ? 3 : 5)
  const lo = Math.min(mn, ticks[0] ?? mn), top = Math.max(mx, ticks[ticks.length - 1] ?? mx)
  const rowH = 32, mT = 6, mB = 24, mR = 64, W = Math.max(280, w), H = mT + mB + rowH * rows.length
  const lw = Math.min(labelWidth, W * 0.35)
  const X = (v: number) => lw + ((v - lo) / (top - lo || 1)) * (W - lw - mR)
  const move = (ev: React.PointerEvent) => {
    const p = rel(ev, ref.current)
    const i = Math.floor((p.y - mT) / rowH), r = rows[i]
    if (!r) { setHi(null); setTip(null); return }
    setHi(i)
    setTip({ x: p.x, y: p.y, content: <>
      <div className="mb-1 font-semibold">{r.label}</div>
      <div className="num">{fmtN(r.mean, digits)} {unit}</div>
      {fin(r.lo) && fin(r.hi) && <div className="num text-fg-mute">{ciText} {fmtN(r.lo, digits)} … {fmtN(r.hi, digits)}</div>}
      {fin(r.n) && <div className="text-fg-mute">n = {r.n}</div>}
      {r.note && <div className="text-fg-mute">{r.note}</div>}</> })
  }
  return (
    <div ref={ref} className="relative w-full" onPointerMove={move} onPointerLeave={() => { setHi(null); setTip(null) }}>
      {w > 0 && <svg width="100%" viewBox={`0 0 ${W} ${H}`} role="img" aria-label={aria} style={{ fontFamily: FONT_SANS }}>
        {ticks.map((t) => <g key={t}><line x1={X(t)} x2={X(t)} y1={mT} y2={H - mB} stroke={t === 0 ? C.axis : C.grid} />
          <text x={X(t)} y={H - 7} textAnchor="middle" fontSize={11} fill={C.mute} fontFamily={FONT_MONO}>{+t.toFixed(4)}</text></g>)}
        {rows.map((r, i) => {
          const y = mT + rowH * i, cy = y + rowH / 2
          return <g key={r.key} opacity={hi != null && hi !== i ? 0.4 : 1}>
            {hi === i && <rect x={0} y={y} width={W} height={rowH} fill={C.line} opacity={0.35} rx={6} />}
            <text x={4} y={cy + 4} fontSize={12} fill={C.fg} fontWeight={r.best ? 700 : 600}>{r.best ? '★ ' : ''}{r.label}</text>
            {fin(r.mean) && <rect x={Math.min(X(0), X(r.mean))} y={y + 7} width={Math.abs(X(r.mean) - X(0))} height={rowH - 14} rx={3} fill={r.color} opacity={0.85} />}
            {fin(r.lo) && fin(r.hi) && <g stroke={C.fg} strokeWidth={1.4}>
              <line x1={X(r.lo)} x2={X(r.hi)} y1={cy} y2={cy} />
              <line x1={X(r.lo)} x2={X(r.lo)} y1={cy - 5} y2={cy + 5} /><line x1={X(r.hi)} x2={X(r.hi)} y1={cy - 5} y2={cy + 5} /></g>}
            <text x={W - 4} y={cy + 4} textAnchor="end" fontSize={11} fill={C.fg2} fontFamily={FONT_MONO}>{fmtN(r.mean, digits)}</text>
          </g>
        })}
      </svg>}
      <Tip tip={tip} width={w} />
    </div>
  )
}

export interface BoxRow { key: string; label: string; color: string; box: Box | null; points: { v: number; label: string }[] }

/** Vertical box plots: box = quartiles, line = median, whiskers = 1.5 IQR, dots = replications, diamond = mean. */
export function BoxPlot({ rows, unit, digits = 2, aria, words, height = 300 }: {
  rows: BoxRow[]; unit: string; digits?: number; aria: string; height?: number
  words: { median: string; quartiles: string; whiskers: string; mean: string; n: string }
}) {
  const [ref, w] = useWidth<HTMLDivElement>()
  const [hi, setHi] = useState<number | null>(null)
  const [tip, setTip] = useState<TipState | null>(null)
  const vals = rows.flatMap((r) => r.points.map((p) => p.v)).filter(fin)
  const mn = Math.min(...vals), mx = Math.max(...vals), pad = (mx - mn) * 0.08 || 1
  const yt = niceTicks(mn - pad, mx + pad, 5)
  const y0 = yt[0] ?? mn, y1 = yt[yt.length - 1] ?? mx
  const W = Math.max(300, w), H = height, mL = 54, mR = 8, mT = 10, mB = 34
  const band = (W - mL - mR) / Math.max(1, rows.length)
  const Y = (v: number) => mT + (1 - (v - y0) / (y1 - y0 || 1)) * (H - mT - mB)
  const move = (ev: React.PointerEvent) => {
    const p = rel(ev, ref.current)
    const i = Math.floor((p.x - mL) / band), r = rows[i]
    if (!r || !r.box) { setHi(null); setTip(null); return }
    setHi(i)
    const b = r.box
    setTip({ x: p.x, y: p.y, content: <>
      <div className="mb-1 font-semibold">{r.label}</div>
      <div className="num">{words.mean} {fmtN(b.mean, digits)} {unit} · {words.median} {fmtN(b.med, digits)}</div>
      <div className="num text-fg-mute">{words.quartiles} {fmtN(b.q1, digits)} … {fmtN(b.q3, digits)}</div>
      <div className="num text-fg-mute">{words.whiskers} {fmtN(b.lo, digits)} … {fmtN(b.hi, digits)}</div>
      <div className="text-fg-mute">{words.n} {b.n}</div></> })
  }
  return (
    <div ref={ref} className="relative w-full" onPointerMove={move} onPointerLeave={() => { setHi(null); setTip(null) }}>
      {w > 0 && vals.length > 0 && <svg width="100%" viewBox={`0 0 ${W} ${H}`} role="img" aria-label={aria} style={{ fontFamily: FONT_SANS }}>
        {yt.map((t) => <g key={t}><line x1={mL} x2={W - mR} y1={Y(t)} y2={Y(t)} stroke={C.grid} />
          <text x={mL - 6} y={Y(t) + 4} textAnchor="end" fontSize={11} fill={C.mute} fontFamily={FONT_MONO}>{+t.toFixed(4)}</text></g>)}
        {rows.map((r, i) => {
          const cx = mL + band * i + band / 2, bw = Math.min(46, band * 0.5), b = r.box
          return <g key={r.key} opacity={hi != null && hi !== i ? 0.4 : 1}>
            {hi === i && <rect x={mL + band * i} y={mT} width={band} height={H - mT - mB} fill={C.line} opacity={0.3} rx={6} />}
            {b && <>
              <line x1={cx} x2={cx} y1={Y(b.lo)} y2={Y(b.q1)} stroke={r.color} strokeWidth={1.4} />
              <line x1={cx} x2={cx} y1={Y(b.q3)} y2={Y(b.hi)} stroke={r.color} strokeWidth={1.4} />
              <line x1={cx - bw / 4} x2={cx + bw / 4} y1={Y(b.lo)} y2={Y(b.lo)} stroke={r.color} strokeWidth={1.4} />
              <line x1={cx - bw / 4} x2={cx + bw / 4} y1={Y(b.hi)} y2={Y(b.hi)} stroke={r.color} strokeWidth={1.4} />
              <rect x={cx - bw / 2} y={Y(b.q3)} width={bw} height={Math.max(1, Y(b.q1) - Y(b.q3))} fill={r.color} fillOpacity={0.18} stroke={r.color} strokeWidth={1.6} rx={3} />
              <line x1={cx - bw / 2} x2={cx + bw / 2} y1={Y(b.med)} y2={Y(b.med)} stroke={C.fg} strokeWidth={2} />
            </>}
            {r.points.map((p, k) => {
              // deterministic jitter so dots do not stack / 点が重ならない固定のずらし
              const jx = ((k * 0.618034) % 1 - 0.5) * bw * 0.8
              return <circle key={k} cx={cx + jx} cy={Y(p.v)} r={2.4} fill={r.color} opacity={0.7} />
            })}
            {b && <rect x={cx - 5} y={Y(b.mean) - 5} width={10} height={10} transform={`rotate(45 ${cx} ${Y(b.mean)})`} fill={C.bg} stroke={C.fg} strokeWidth={1.8} />}
            <text x={cx} y={H - 12} textAnchor="middle" fontSize={11} fill={hi === i ? C.fg : C.mute}>{r.label.length > 12 && band < 90 ? r.label.slice(0, 10) + '…' : r.label}</text>
          </g>
        })}
      </svg>}
      <Tip tip={tip} width={w} />
    </div>
  )
}
