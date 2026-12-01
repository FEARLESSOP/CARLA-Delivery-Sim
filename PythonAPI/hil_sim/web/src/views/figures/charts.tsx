// Interactive, responsive versions of the publication figures, drawn from the numbers the Python
// figure script plotted (index.json "chart"): the same values as the PNG / EPS files. Every chart
// follows the pointer (highlight + exact numbers), legends hide / highlight series.
// 論文用の図の対話的な版（Python が描いた数値から）。ポインタで強調と数値表示、凡例で表示切替。
import { useMemo, useState } from 'react'
import { C, FONT_MONO, FONT_SANS } from '@/lib/colors'
import { Bars, Legend, Tip, fmtN, niceTicks, rel, useWidth, type BarRow, type TipState } from '../paper1/charts'

type N = number | null
const fin = (v: N | undefined): v is number => v != null && isFinite(v)
const digitsFor = (span: number) => (span >= 100 ? 0 : span >= 10 ? 1 : span >= 1 ? 2 : 3)

// ---- intervals: value with a 95 % interval per row (means / IQM, probabilities, differences) ----
interface Mark { name: string; v: N; lo: N; hi: N; open?: boolean }
interface IRow { key: string; label: string; color: string; marks: Mark[]; verdict?: string; n?: number; seeds?: N[]; p?: N }
export interface IntervalSpec { type: 'intervals'; ref?: number; signed?: boolean; x_min?: number; x_max?: number; panels: { title: string; rows: IRow[] }[] }

function IntervalPanel({ spec, panel }: { spec: IntervalSpec; panel: { title: string; rows: IRow[] } }) {
  const [ref, w] = useWidth<HTMLDivElement>()
  const [hi, setHi] = useState<number | null>(null)
  const [tip, setTip] = useState<TipState | null>(null)
  const rows = panel.rows
  const vals = rows.flatMap((r) => r.marks.flatMap((m) => [m.lo, m.hi, m.v])).filter(fin)
  if (spec.ref != null) vals.push(spec.ref)
  let lo = spec.x_min ?? Math.min(...vals), hiV = spec.x_max ?? Math.max(...vals)
  if (spec.x_min == null || spec.x_max == null) { const pad = (hiV - lo) * 0.08 || 1; lo -= spec.x_min == null ? pad : 0; hiV += spec.x_max == null ? pad : 0 }
  const ticks = niceTicks(lo, hiV, w < 420 ? 4 : 6)
  lo = Math.min(lo, ticks[0] ?? lo); hiV = Math.max(hiV, ticks[ticks.length - 1] ?? hiV)
  const labelW = Math.min(170, Math.max(90, w * 0.32)), rowH = rows.some((r) => r.marks.length > 1) ? 38 : 30, mT = 6, mB = 24, mR = 14
  const W = Math.max(280, w), H = mT + mB + rowH * rows.length
  const X = (v: number) => labelW + ((v - lo) / (hiV - lo || 1)) * (W - labelW - mR)
  const dg = digitsFor(hiV - lo)
  const move = (ev: React.PointerEvent) => {
    const p = rel(ev, ref.current)
    const i = Math.floor((p.y - mT) / rowH)
    const r = rows[i]
    if (!r) { setHi(null); setTip(null); return }
    setHi(i)
    setTip({ x: p.x, y: p.y, content: <>
      <div className="mb-1 font-semibold">{r.label}</div>
      {r.marks.map((m) => <div key={m.name} className="num">{m.name}: <b>{fmtN(m.v, dg, spec.signed)}</b> <span className="text-fg-mute">(95 % {fmtN(m.lo, dg, spec.signed)} … {fmtN(m.hi, dg, spec.signed)})</span></div>)}
      {r.verdict && <div style={{ color: r.color }}>{r.verdict}</div>}
      {r.n != null && <div className="text-fg-mute">n = {r.n}</div>}
      {r.seeds && r.seeds.length > 0 && <div className="num text-fg-mute">seeds: {r.seeds.map((s) => fmtN(s, dg, true)).join(', ')}</div>}
      {fin(r.p) && <div className="num text-fg-mute">p = {fmtN(r.p, 3)}</div>}</> })
  }
  return (
    <div className="flex min-w-0 flex-col gap-1">
      <div className="text-xs font-semibold text-fg-2">{panel.title}</div>
      <div ref={ref} className="relative w-full" onPointerMove={move} onPointerLeave={() => { setHi(null); setTip(null) }}>
        {w > 0 && <svg width="100%" viewBox={`0 0 ${W} ${H}`} role="img" aria-label={panel.title} style={{ fontFamily: FONT_SANS }}>
          {ticks.map((t) => <g key={t}>
            <line x1={X(t)} x2={X(t)} y1={mT} y2={H - mB} stroke={t === spec.ref ? C.fg2 : C.grid} strokeWidth={t === spec.ref ? 1.3 : 1} />
            <text x={X(t)} y={H - 7} textAnchor="middle" fontSize={11} fill={C.mute} fontFamily={FONT_MONO}>{+t.toFixed(4)}</text></g>)}
          {spec.ref != null && !ticks.includes(spec.ref) && <line x1={X(spec.ref)} x2={X(spec.ref)} y1={mT} y2={H - mB} stroke={C.fg2} strokeDasharray="4 3" />}
          {rows.map((r, i) => {
            const y0 = mT + rowH * i
            return <g key={r.key} opacity={hi != null && hi !== i ? 0.35 : 1}>
              {hi === i && <rect x={0} y={y0} width={W} height={rowH} fill={C.line} opacity={0.35} rx={6} />}
              <text x={4} y={y0 + rowH / 2 + 4} fontSize={11.5} fill={C.fg} fontWeight={600}>{r.label.length > 26 && w < 520 ? r.label.slice(0, 24) + '…' : r.label}</text>
              {r.marks.map((m, k) => {
                const y = y0 + rowH / 2 + (r.marks.length > 1 ? (k - (r.marks.length - 1) / 2) * 11 : 0)
                if (!fin(m.v)) return null
                return <g key={m.name}>
                  {fin(m.lo) && fin(m.hi) && <line x1={X(m.lo)} x2={X(m.hi)} y1={y} y2={y} stroke={r.color} strokeWidth={hi === i ? 4 : 2.6} strokeLinecap="round" />}
                  {m.open ? <rect x={X(m.v) - 4.5} y={y - 4.5} width={9} height={9} transform={`rotate(45 ${X(m.v)} ${y})`} fill={C.card} stroke={r.color} strokeWidth={2} />
                    : <circle cx={X(m.v)} cy={y} r={hi === i ? 6 : 4.8} fill={r.color} stroke={C.bg} strokeWidth={1} />}
                </g>
              })}
            </g>
          })}
        </svg>}
        <Tip tip={tip} width={w} />
      </div>
    </div>
  )
}

export function IntervalChart({ spec }: { spec: IntervalSpec }) {
  const many = spec.panels.length > 1
  const marks = Array.from(new Set(spec.panels.flatMap((p) => p.rows.flatMap((r) => r.marks.map((m) => `${m.name}|${m.open ? 1 : 0}`)))))
  return (
    <div className="flex flex-col gap-2">
      {marks.length > 1 && <div className="flex gap-4 text-[11px] text-fg-mute">{marks.map((k) => { const [n, o] = k.split('|')
        return <span key={k} className="inline-flex items-center gap-1.5">{o === '1' ? <span className="inline-block h-2 w-2 rotate-45 border border-fg-2" /> : <span className="inline-block h-2 w-2 rounded-full bg-fg-2" />}{n}</span> })}</div>}
      <div className={`grid gap-4 ${many ? 'md:grid-cols-2' : ''}`}>
        {spec.panels.map((p) => <IntervalPanel key={p.title} spec={spec} panel={p} />)}
      </div>
    </div>
  )
}

// ---- lines with optional 95 % bands, right axis, log x, panels ----
interface LSeries { key: string; label: string; color: string; points: N[][]; dash?: boolean; bold?: boolean; axis?: 'right'; step?: boolean }
export interface LineSpec { type: 'lines'; x_label?: string; y_label?: string; y2_label?: string; y_min?: number; y_max?: number; x_log?: boolean
  x_ticks?: number[]; x_tick_labels?: string[]; markers?: boolean; series?: LSeries[]; panels?: { title: string; series: LSeries[] }[] }

function LinePanel({ spec, series, title, height }: { spec: LineSpec; series: LSeries[]; title?: string; height: number }) {
  const [ref, w] = useWidth<HTMLDivElement>()
  const [hover, setHover] = useState<string | null>(null)
  const [hidden, setHidden] = useState<Set<string>>(new Set())
  const [cx, setCx] = useState<number | null>(null)
  const [tip, setTip] = useState<TipState | null>(null)
  const vis = series.filter((s) => !hidden.has(s.key) && s.points.length)
  const left = vis.filter((s) => s.axis !== 'right'), right = vis.filter((s) => s.axis === 'right')
  const tx = (v: number) => (spec.x_log ? Math.log10(Math.max(v, 1e-9)) : v)
  const xsAll = useMemo(() => [...new Set(vis.flatMap((s) => s.points.map((p) => p[0]).filter(fin)))].sort((a, b) => a - b), [vis])
  const yr = (ss: LSeries[], lo0?: number, hi0?: number) => {
    const v = ss.flatMap((s) => s.points.flatMap((p) => [p[1], p[2], p[3]])).filter(fin)
    let a = lo0 ?? Math.min(...v), b = hi0 ?? Math.max(...v)
    if (!isFinite(a) || !isFinite(b)) { a = 0; b = 1 }
    const pad = (b - a) * 0.06 || 1
    if (lo0 == null) a -= pad
    if (hi0 == null) b += pad
    const t = niceTicks(a, b, 5)
    return { t, a: lo0 ?? Math.min(a, t[0] ?? a), b: hi0 ?? Math.max(b, t[t.length - 1] ?? b) }
  }
  const L1 = yr(left, spec.y_min, spec.y_max), R1 = right.length ? yr(right) : null
  const W = Math.max(300, w), H = height, mL = 52, mR = R1 ? 52 : 14, mT = 10, mB = spec.x_label ? 40 : 26
  const x0 = tx(xsAll[0] ?? 0), x1 = tx(xsAll[xsAll.length - 1] ?? 1)
  const X = (v: number) => mL + ((tx(v) - x0) / (x1 - x0 || 1)) * (W - mL - mR)
  const Y = (v: number, r?: boolean) => { const s = r && R1 ? R1 : L1; return mT + (1 - (v - s.a) / (s.b - s.a || 1)) * (H - mT - mB) }
  const xt = spec.x_ticks ?? (spec.x_tick_labels ? spec.x_tick_labels.map((_, i) => i) : niceTicks(xsAll[0] ?? 0, xsAll[xsAll.length - 1] ?? 1, w < 500 ? 3 : 6))
  const xl = (v: number) => (spec.x_tick_labels ? spec.x_tick_labels[Math.round(v)] ?? '' : +v.toFixed(3) + '')
  const dg = digitsFor(L1.b - L1.a)
  const path = (s: LSeries) => {
    const pts = s.points.filter((p) => fin(p[0]) && fin(p[1]))
    if (!s.step) return pts.map((p, i) => `${i ? 'L' : 'M'}${X(p[0]!)},${Y(p[1]!, s.axis === 'right')}`).join(' ')
    return pts.map((p, i) => i ? `H${X(p[0]!)}V${Y(p[1]!, true)}` : `M${X(p[0]!)},${Y(p[1]!, true)}`).join(' ')
  }
  const band = (s: LSeries) => {
    const pts = s.points.filter((p) => fin(p[0]) && fin(p[2]) && fin(p[3]))
    if (pts.length < 2) return null
    return pts.map((p, i) => `${i ? 'L' : 'M'}${X(p[0]!)},${Y(p[3]!)}`).join(' ') + ' ' +
      pts.slice().reverse().map((p) => `L${X(p[0]!)},${Y(p[2]!)}`).join(' ') + ' Z'
  }
  const move = (ev: React.PointerEvent) => {
    const p = rel(ev, ref.current)
    if (!xsAll.length || p.x < mL - 10 || p.x > W - mR + 10) { setCx(null); setTip(null); return }
    let nx = xsAll[0]
    for (const v of xsAll) if (Math.abs(X(v) - p.x) < Math.abs(X(nx) - p.x)) nx = v
    setCx(nx)
    const at = vis.map((s) => ({ s, pt: s.points.reduce<N[] | null>((b, q) => (fin(q[0]) && (!b || Math.abs(q[0] - nx) < Math.abs(b[0]! - nx)) ? q : b), null) }))
      .filter((o) => o.pt && fin(o.pt[1]) && Math.abs(X(o.pt[0]!) - X(nx)) < 12)
    setTip({ x: p.x, y: p.y, content: <>
      <div className="mb-1 font-semibold">{spec.x_label ?? ''} {spec.x_tick_labels ? xl(nx) : fmtN(nx, digitsFor((xsAll[xsAll.length - 1] ?? 1) - (xsAll[0] ?? 0)))}</div>
      {at.map(({ s, pt }) => <div key={s.key} className={`flex justify-between gap-4 ${hover === s.key ? 'font-semibold text-fg' : 'text-fg-2'}`}>
        <span className="inline-flex items-center gap-1.5"><span className="h-2 w-2 rounded-full" style={{ background: s.color }} />{s.label}</span>
        <span className="num">{fmtN(pt![1], s.axis === 'right' ? 0 : dg)}{fin(pt![2]) && fin(pt![3]) ? <span className="text-fg-mute"> ({fmtN(pt![2], dg)}…{fmtN(pt![3], dg)})</span> : null}{fin(pt![4]) ? <span className="text-fg-mute"> n={pt![4]}</span> : null}</span></div>)}</> })
  }
  return (
    <div className="flex min-w-0 flex-col gap-1.5">
      {title && <div className="text-xs font-semibold text-fg-2">{title}</div>}
      <Legend items={series} hover={hover} hidden={hidden} onHover={setHover}
        onToggle={(k) => setHidden((h) => { const n = new Set(h); if (n.has(k)) n.delete(k); else n.add(k); return n })} />
      <div ref={ref} className="relative w-full" onPointerMove={move} onPointerLeave={() => { setCx(null); setTip(null) }}>
        {w > 0 && <svg width="100%" viewBox={`0 0 ${W} ${H}`} role="img" aria-label={title ?? spec.y_label ?? 'chart'} style={{ fontFamily: FONT_SANS }}>
          {L1.t.map((t) => <g key={t}><line x1={mL} x2={W - mR} y1={Y(t)} y2={Y(t)} stroke={C.grid} />
            <text x={mL - 6} y={Y(t) + 4} textAnchor="end" fontSize={11} fill={C.mute} fontFamily={FONT_MONO}>{+t.toFixed(3)}</text></g>)}
          {R1 && R1.t.map((t) => <text key={t} x={W - mR + 6} y={Y(t, true) + 4} fontSize={11} fill={C.mute} fontFamily={FONT_MONO}>{+t.toFixed(0)}</text>)}
          {xt.map((t) => <text key={t} x={X(t)} y={H - (spec.x_label ? 24 : 8)} textAnchor="middle" fontSize={11} fill={C.mute} fontFamily={FONT_MONO}>{xl(t)}</text>)}
          {spec.x_label && <text x={(mL + W - mR) / 2} y={H - 6} textAnchor="middle" fontSize={11} fill={C.fg2}>{spec.x_label}</text>}
          {spec.y_label && <text transform={`translate(12 ${(mT + H - mB) / 2}) rotate(-90)`} textAnchor="middle" fontSize={11} fill={C.fg2}>{spec.y_label.length > 42 ? spec.y_label.slice(0, 40) + '…' : spec.y_label}</text>}
          {R1 && spec.y2_label && <text transform={`translate(${W - 8} ${(mT + H - mB) / 2}) rotate(90)`} textAnchor="middle" fontSize={11} fill={C.mute}>{spec.y2_label}</text>}
          {vis.map((s) => { const b = band(s); return b ? <path key={s.key + 'b'} d={b} fill={s.color} opacity={hover && hover !== s.key ? 0.04 : 0.14} stroke="none" /> : null })}
          {vis.map((s) => <path key={s.key} d={path(s)} fill="none" stroke={s.color} strokeWidth={(hover === s.key ? 3.2 : s.bold ? 2.4 : 1.6) * (s.axis === 'right' ? 0.7 : 1)}
            strokeDasharray={s.dash ? '5 4' : undefined} opacity={hover && hover !== s.key ? 0.25 : 0.95} />)}
          {spec.markers && vis.map((s) => s.points.filter((p) => fin(p[0]) && fin(p[1])).map((p, i) => (
            <circle key={s.key + i} cx={X(p[0]!)} cy={Y(p[1]!, s.axis === 'right')} r={3} fill={s.color} opacity={hover && hover !== s.key ? 0.3 : 1} />)))}
          {cx != null && <line x1={X(cx)} x2={X(cx)} y1={mT} y2={H - mB} stroke={C.fg2} strokeDasharray="3 3" />}
        </svg>}
        <Tip tip={tip} width={w} />
      </div>
    </div>
  )
}

export function LineBandChart({ spec }: { spec: LineSpec }) {
  if (spec.panels?.length) {
    const many = spec.panels.length > 1
    return <div className={`grid gap-4 ${many ? 'md:grid-cols-2' : ''}`}>
      {spec.panels.map((p) => <LinePanel key={p.title} spec={spec} series={p.series} title={p.title} height={240} />)}
    </div>
  }
  return <LinePanel spec={spec} series={spec.series ?? []} height={300} />
}

// ---- heat map table: method x situation / ヒートマップ ----
export interface HeatSpec { type: 'heatmap'; rows: string[]; row_colors?: string[]; cols: string[]; values: N[][]; deltas: N[][]; lim: number; value_label: string; delta_label: string }

export function HeatmapChart({ spec }: { spec: HeatSpec }) {
  const [hot, setHot] = useState<[number, number] | null>(null)
  const col = (d: N) => {
    if (!fin(d)) return 'transparent'
    const f = Math.min(1, Math.abs(d) / (spec.lim || 1))
    return d >= 0 ? `rgba(59,130,246,${0.12 + 0.75 * f})` : `rgba(239,68,68,${0.12 + 0.75 * f})`
  }
  return (
    <div className="overflow-x-auto">
      <table className="num w-full border-separate border-spacing-0.5 text-[11px]" onMouseLeave={() => setHot(null)}>
        <thead><tr><th />{spec.cols.map((c, j) => <th key={c} className={`px-1 py-1 text-left font-medium ${hot?.[1] === j ? 'text-fg' : 'text-fg-mute'}`}>{c}</th>)}</tr></thead>
        <tbody>{spec.rows.map((r, i) => <tr key={r}>
          <td className={`whitespace-nowrap pr-2 font-semibold ${hot?.[0] === i ? 'text-fg' : 'text-fg-2'}`}>
            <span className="mr-1.5 inline-block h-2 w-2 rounded-full" style={{ background: spec.row_colors?.[i] ?? C.mute }} />{r}</td>
          {spec.cols.map((c, j) => {
            const on = hot?.[0] === i && hot?.[1] === j
            return <td key={c} onMouseEnter={() => setHot([i, j])} title={`${r} · ${c}\n${spec.value_label}: ${fmtN(spec.values[i][j], 2)}\n${spec.delta_label}: ${fmtN(spec.deltas[i][j], 2, true)}`}
              className={`cursor-default rounded px-1.5 py-1 text-center ${on ? 'ring-2 ring-fg' : ''}`} style={{ background: col(spec.deltas[i][j]) }}>
              <div className="text-fg">{fmtN(spec.values[i][j], 1)}</div>
              <div className="text-[10px] text-fg-2">{fmtN(spec.deltas[i][j], 1, true)}</div></td>
          })}
        </tr>)}</tbody>
      </table>
      {hot && <div className="mt-1 text-[11px] text-fg-2">{spec.rows[hot[0]]} · {spec.cols[hot[1]]}: {spec.value_label} <b className="num">{fmtN(spec.values[hot[0]][hot[1]], 2)}</b>, {spec.delta_label} <b className="num">{fmtN(spec.deltas[hot[0]][hot[1]], 2, true)}</b></div>}
    </div>
  )
}

// ---- grouped vertical bars with 95 % whiskers / 区間付きの縦棒 ----
export interface GroupSpec { type: 'groupbars'; groups: string[]; y_label?: string; series: { key: string; label: string; color: string; values: (N[] | null)[] }[] }

export function GroupBarsChart({ spec }: { spec: GroupSpec }) {
  const [ref, w] = useWidth<HTMLDivElement>()
  const [hover, setHover] = useState<string | null>(null)
  const [hidden, setHidden] = useState<Set<string>>(new Set())
  const [hg, setHg] = useState<number | null>(null)
  const [tip, setTip] = useState<TipState | null>(null)
  const vis = spec.series.filter((s) => !hidden.has(s.key))
  const v = vis.flatMap((s) => s.values.flatMap((x) => (x ? [x[1], x[2]] : []))).filter(fin)
  const mn = Math.min(...v), mx = Math.max(...v), pad = (mx - mn) * 0.15 || 1
  const yt = niceTicks(mn - pad, mx + pad, 5)
  const y0 = yt[0] ?? mn, y1 = yt[yt.length - 1] ?? mx
  const W = Math.max(320, w), H = 300, mL = 46, mR = 10, mT = 10, mB = 54
  const gw = (W - mL - mR) / spec.groups.length, bw = (gw * 0.8) / Math.max(1, vis.length)
  const Y = (x: number) => mT + (1 - (x - y0) / (y1 - y0 || 1)) * (H - mT - mB)
  const move = (ev: React.PointerEvent) => {
    const p = rel(ev, ref.current)
    const g = Math.floor((p.x - mL) / gw)
    if (g < 0 || g >= spec.groups.length) { setHg(null); setTip(null); return }
    setHg(g)
    setTip({ x: p.x, y: p.y, content: <>
      <div className="mb-1 font-semibold">{spec.groups[g]}</div>
      {vis.map((s) => { const x = s.values[g]; return <div key={s.key} className="flex justify-between gap-4 text-fg-2">
        <span className="inline-flex items-center gap-1.5"><span className="h-2 w-2 rounded-sm" style={{ background: s.color }} />{s.label}</span>
        <span className="num">{x ? <>{fmtN(x[0], 2)} <span className="text-fg-mute">({fmtN(x[1], 2)}…{fmtN(x[2], 2)})</span></> : '–'}</span></div> })}</> })
  }
  return (
    <div className="flex flex-col gap-1.5">
      <Legend items={spec.series} hover={hover} hidden={hidden} onHover={setHover}
        onToggle={(k) => setHidden((h) => { const n = new Set(h); if (n.has(k)) n.delete(k); else n.add(k); return n })} />
      <div ref={ref} className="relative w-full" onPointerMove={move} onPointerLeave={() => { setHg(null); setTip(null) }}>
        {w > 0 && <svg width="100%" viewBox={`0 0 ${W} ${H}`} role="img" aria-label={spec.y_label ?? 'bars'} style={{ fontFamily: FONT_SANS }}>
          {yt.map((t) => <g key={t}><line x1={mL} x2={W - mR} y1={Y(t)} y2={Y(t)} stroke={C.grid} />
            <text x={mL - 6} y={Y(t) + 4} textAnchor="end" fontSize={11} fill={C.mute} fontFamily={FONT_MONO}>{+t.toFixed(2)}</text></g>)}
          {spec.groups.map((g, gi) => <g key={g} opacity={hg != null && hg !== gi ? 0.45 : 1}>
            {hg === gi && <rect x={mL + gi * gw} y={mT} width={gw} height={H - mT - mB} fill={C.line} opacity={0.3} rx={6} />}
            {vis.map((s, k) => { const x = s.values[gi]; if (!x || !fin(x[0])) return null
              const bx = mL + gi * gw + gw * 0.1 + k * bw
              return <g key={s.key} opacity={hover && hover !== s.key ? 0.3 : 1}>
                <rect x={bx} y={Y(x[0])} width={bw * 0.9} height={Math.max(0, H - mB - Y(x[0]))} fill={s.color} rx={2} />
                {fin(x[1]) && fin(x[2]) && <line x1={bx + bw * 0.45} x2={bx + bw * 0.45} y1={Y(x[1])} y2={Y(x[2])} stroke={C.fg} strokeWidth={1.2} />}
              </g> })}
            <text x={mL + gi * gw + gw / 2} y={H - mB + 16} textAnchor="middle" fontSize={10.5} fill={C.fg2}>{g.length > 14 && gw < 110 ? g.slice(0, 12) + '…' : g}</text>
          </g>)}
          {spec.y_label && <text transform={`translate(12 ${(mT + H - mB) / 2}) rotate(-90)`} textAnchor="middle" fontSize={11} fill={C.fg2}>{spec.y_label}</text>}
        </svg>}
        <Tip tip={tip} width={w} />
      </div>
    </div>
  )
}

// ---- scatter: method means (big) and per-seed points / 散布図 ----
export interface ScatterSpec { type: 'scatter'; x_label: string; y_label: string; points: { key: string; label: string; color: string; x: number; y: number; big?: boolean; star?: boolean }[] }

export function ScatterChart({ spec }: { spec: ScatterSpec }) {
  const [ref, w] = useWidth<HTMLDivElement>()
  const [hot, setHot] = useState<number | null>(null)
  const [tip, setTip] = useState<TipState | null>(null)
  const pts = spec.points
  const xs = pts.map((p) => p.x), ys = pts.map((p) => p.y)
  const px = (Math.max(...xs) - Math.min(...xs)) * 0.08 || 1, py = (Math.max(...ys) - Math.min(...ys)) * 0.1 || 1
  const xt = niceTicks(Math.min(...xs) - px, Math.max(...xs) + px, w < 500 ? 4 : 6), yt = niceTicks(Math.min(...ys) - py, Math.max(...ys) + py, 5)
  const W = Math.max(300, w), H = 320, mL = 52, mR = 14, mT = 10, mB = 40
  const x0 = xt[0], x1 = xt[xt.length - 1], y0 = yt[0], y1 = yt[yt.length - 1]
  const X = (v: number) => mL + ((v - x0) / (x1 - x0 || 1)) * (W - mL - mR)
  const Y = (v: number) => mT + (1 - (v - y0) / (y1 - y0 || 1)) * (H - mT - mB)
  const move = (ev: React.PointerEvent) => {
    const p = rel(ev, ref.current)
    let best = -1, bd = 1e9
    pts.forEach((q, i) => { const d = Math.hypot(X(q.x) - p.x, Y(q.y) - p.y); if (d < bd) { bd = d; best = i } })
    if (best < 0 || bd > 30) { setHot(null); setTip(null); return }
    const q = pts[best]
    setHot(best)
    setTip({ x: p.x, y: p.y, content: <><div className="font-semibold">{q.label}</div>
      <div className="num">{spec.y_label}: {fmtN(q.y, 2)}</div><div className="num">{spec.x_label}: {fmtN(q.x, 1)}</div></> })
  }
  return (
    <div ref={ref} className="relative w-full" onPointerMove={move} onPointerLeave={() => { setHot(null); setTip(null) }}>
      {w > 0 && <svg width="100%" viewBox={`0 0 ${W} ${H}`} role="img" aria-label={spec.y_label} style={{ fontFamily: FONT_SANS }}>
        {yt.map((t) => <g key={t}><line x1={mL} x2={W - mR} y1={Y(t)} y2={Y(t)} stroke={C.grid} />
          <text x={mL - 6} y={Y(t) + 4} textAnchor="end" fontSize={11} fill={C.mute} fontFamily={FONT_MONO}>{+t.toFixed(2)}</text></g>)}
        {xt.map((t) => <text key={t} x={X(t)} y={H - 24} textAnchor="middle" fontSize={11} fill={C.mute} fontFamily={FONT_MONO}>{+t.toFixed(1)}</text>)}
        <text x={(mL + W - mR) / 2} y={H - 6} textAnchor="middle" fontSize={11} fill={C.fg2}>{spec.x_label}</text>
        <text transform={`translate(12 ${(mT + H - mB) / 2}) rotate(-90)`} textAnchor="middle" fontSize={11} fill={C.fg2}>{spec.y_label}</text>
        {pts.map((q, i) => q.big ? null : <circle key={i} cx={X(q.x)} cy={Y(q.y)} r={hot === i ? 5 : 3.2} fill={q.color} opacity={hot != null && hot !== i ? 0.25 : 0.5} />)}
        {pts.map((q, i) => !q.big ? null : <g key={i} opacity={hot != null && hot !== i && pts[hot]?.key !== q.key ? 0.35 : 1}>
          {q.star ? <polygon points={star(X(q.x), Y(q.y), hot === i ? 11 : 9)} fill={q.color} stroke={C.fg} strokeWidth={0.8} />
            : <circle cx={X(q.x)} cy={Y(q.y)} r={hot === i ? 9 : 7} fill={q.color} stroke={C.fg} strokeWidth={0.8} />}
          {w > 520 && <text x={X(q.x) + 10} y={Y(q.y) - 8} fontSize={10.5} fill={C.fg2}>{q.label}</text>}
        </g>)}
      </svg>}
      <Tip tip={tip} width={w} />
    </div>
  )
}

function star(cx: number, cy: number, r: number) {
  return Array.from({ length: 10 }, (_, i) => { const a = (Math.PI / 5) * i - Math.PI / 2, rr = i % 2 ? r * 0.45 : r
    return `${cx + rr * Math.cos(a)},${cy + rr * Math.sin(a)}` }).join(' ')
}

// ---- stacked shares / counts: the results page's Bars / 積み上げ横棒 ----
export interface StackSpec { type: 'stacked'; unit: string; digits?: number; rows: BarRow[] }

export function StackedChart({ spec }: { spec: StackSpec }) {
  const items = spec.rows[0]?.segs.map((s) => ({ key: s.key, label: s.label, color: s.color })) ?? []
  return (
    <div className="flex flex-col gap-1.5">
      <div className="flex flex-wrap gap-3 text-xs text-fg-2">{items.map((it) => <span key={it.key} className="inline-flex items-center gap-1.5">
        <span className="h-2.5 w-2.5 rounded-sm" style={{ background: it.color }} />{it.label}</span>)}</div>
      <Bars rows={spec.rows} unit={spec.unit} digits={spec.digits ?? 1} aria="stacked bars" labelWidth={170} />
    </div>
  )
}

export type ChartSpec = IntervalSpec | LineSpec | HeatSpec | GroupSpec | ScatterSpec | StackSpec

export function FigureChart({ spec }: { spec: ChartSpec }) {
  switch (spec.type) {
    case 'intervals': return <IntervalChart spec={spec} />
    case 'lines': return <LineBandChart spec={spec} />
    case 'heatmap': return <HeatmapChart spec={spec} />
    case 'groupbars': return <GroupBarsChart spec={spec} />
    case 'scatter': return <ScatterChart spec={spec} />
    case 'stacked': return <StackedChart spec={spec} />
    default: return null
  }
}
