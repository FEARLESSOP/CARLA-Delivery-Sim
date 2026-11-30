import { useEffect, useRef, useState, type PointerEvent } from 'react'
import { Check, RotateCcw, Save, X } from 'lucide-react'
import '@/i18n/droneRates'
import { usePoll } from '@/lib/poll'
import { useCanvas } from '@/lib/canvas'
import { C, FONT_MONO } from '@/lib/colors'
import { useLang, useT } from '@/lib/i18n'
import { cn } from '@/lib/utils'
import { Button, Card, EmptyState, TextInput } from '@/components/ui'
import { ParamRow, SaveBadge, splitUnit, stepDecimals, useSaver } from './parts'
import type { Values } from './types'

// Settings > Drone rates: the free-roam FPV drone's rates (play_drone.py,
// drone_rates.py -> drone_rates.json). Per-axis Betaflight rates with a live
// rate-curve chart, ACRO 3D thrust, ANGLE mode, dead zone and FPV camera,
// presets with their max deg/s, "save as custom", reset. Polled every second;
// edits are POSTed 200 ms after the last move and play_drone.py applies them
// mid-flight within about a second. Local pieces (the kit lacks them): a
// numeric input beside each slider, the curve chart.
// 設定 > ドローンのレート（FPV ドローン自由飛行）。軸ごとの Betaflight レートと
// レートカーブ、ACRO 3D の推力、ANGLE、不感帯、FPV カメラ、プリセット。飛行中に約 1 秒で反映。

const AXES = ['roll', 'pitch', 'yaw'] as const
type Axis = (typeof AXES)[number]
const AXIS_COL: Record<Axis, string> = { roll: C.s1, pitch: C.s2, yaw: C.s3 }

/* /api/drone_rates (dashboard.py -> drone_rates.api_state) */
interface DrParam {
  key: string; min: number; max: number; step: number; group: string
  en: string; ja: string; help: string; help_ja: string
}
interface DrGroup { key: string; en: string; ja: string }
interface DrPreset { key: string; en: string; ja: string; values: Values; max_dps: Record<Axis, number> }
interface DrInfo {
  values: Values; defaults: Values; preset: string; max_dps: Record<Axis, number>
  params: DrParam[]; groups: DrGroup[]; presets: DrPreset[]; user_presets: DrPreset[]; error: string | null
}
interface DrPost {
  preset?: string; reset?: boolean; values?: Values; save_preset?: string; delete_preset?: string
}

/** Betaflight rates, same maths as drone_rates.bf_rate (Betaflight 4.x).
 *  Betaflight のレート式（drone_rates.bf_rate と同じ） */
function bfRate(stick: number, rc: number, sr: number, expo: number): number {
  let s = Math.max(-1, Math.min(1, stick))
  const a = Math.abs(s)
  if (expo) s = s * a ** 3 * expo + s * (1 - expo)
  const rcEff = rc <= 2 ? rc : rc + (rc - 2) * 14.54
  let rate = 200 * rcEff * s
  if (sr) rate /= Math.max(0.01, Math.min(1, 1 - a * sr))
  return rate
}
const axisRate = (V: Values, ax: Axis, s: number) =>
  bfRate(s, V[`${ax}_rc_rate`] ?? 1, V[`${ax}_super_rate`] ?? 0.7, V[`${ax}_expo`] ?? 0.2)
const maxOf = (V: Values, ax: Axis) => Math.round(axisRate(V, ax, 1))

/* ------------------------------------------------------- number input */
/** Typed value beside a slider: applies while typing when valid, clamps on
 *  blur / Enter. / スライダー横の数値入力（確定時に範囲内へ丸める） */
function NumBox({ value, min, max, step, label, onChange }: {
  value: number; min: number; max: number; step: number; label: string; onChange: (v: number) => void
}) {
  const shown = (v: number) => Number(v).toFixed(stepDecimals(step))
  const [txt, setTxt] = useState(shown(value))
  const [focus, setFocus] = useState(false)
  useEffect(() => { if (!focus) setTxt(shown(value)) }, [value, focus]) // eslint-disable-line react-hooks/exhaustive-deps
  const commit = (s: string) => {
    const n = Number(s)
    if (s.trim() !== '' && Number.isFinite(n)) onChange(Math.max(min, Math.min(max, n)))
    else setTxt(shown(value))
  }
  return (
    <input type="number" inputMode="decimal" aria-label={label} min={min} max={max} step={step} value={txt}
      onFocus={() => setFocus(true)}
      onBlur={() => { setFocus(false); commit(txt) }}
      onKeyDown={(e) => { if (e.key === 'Enter') e.currentTarget.blur() }}
      onChange={(e) => {
        const s = e.target.value
        setTxt(s)
        const n = Number(s)
        if (s.trim() !== '' && Number.isFinite(n) && n >= min && n <= max) onChange(n)
      }}
      className="num mt-1 h-7 w-[4.75rem] shrink-0 rounded-md border border-line bg-surface px-2 text-right text-sm text-fg outline-none focus:border-accent" />
  )
}

/** Slider + reset (ParamRow) + numeric input. / スライダーと数値入力の 1 行 */
function Row({ p, label, value, def, onChange }: {
  p: DrParam; label?: string; value: number; def: number | undefined; onChange: (v: number) => void
}) {
  const { lang } = useLang()
  const text = label ?? (lang === 'ja' ? p.ja : p.en)
  // "(g)" and "(deg/s)" are not splitUnit units / splitUnit が扱わない単位をここで分ける
  const m = /^(.*\S)\s*\((g|deg\/s)\)$/.exec(text)
  const [name, unit] = m ? [m[1], m[2] === 'g' ? 'g' : '°/s'] : splitUnit(text)
  const help = (lang === 'ja' ? p.help_ja : p.help) || undefined
  return (
    <div className="flex items-start gap-2">
      <div className="min-w-0 flex-1">
        <ParamRow label={name} unit={unit} help={help} value={value} def={def}
          min={p.min} max={p.max} step={p.step} onChange={onChange} />
      </div>
      <NumBox value={value} min={p.min} max={p.max} step={p.step} label={name} onChange={onChange} />
    </div>
  )
}

/* ------------------------------------------------------- rate curves */
function RateCurve({ values, defaults }: { values: Values; defaults: Values }) {
  const t = useT()
  const [hover, setHover] = useState<number | null>(null)
  const maxes = AXES.map((ax) => axisRate(values, ax, 1))
  const peak = Math.max(...maxes, axisRate(defaults, 'roll', 1), 200)
  const gstep = peak <= 600 ? 100 : peak <= 1400 ? 200 : 500
  const top = Math.ceil((peak * 1.05) / gstep) * gstep
  const PAD = { l: 46, r: 12, t: 22, b: 24 }

  const ref = useCanvas((ctx, w, h) => {
    const X = (s: number) => PAD.l + s * (w - PAD.l - PAD.r)
    const Y = (v: number) => PAD.t + (1 - v / top) * (h - PAD.t - PAD.b)
    ctx.font = `11px ${FONT_MONO}`
    ctx.lineWidth = 1
    ctx.strokeStyle = C.grid
    ctx.fillStyle = C.mute
    ctx.textAlign = 'right'
    for (let v = 0; v <= top + 1e-6; v += gstep) {
      ctx.beginPath(); ctx.moveTo(X(0), Y(v)); ctx.lineTo(X(1), Y(v)); ctx.stroke()
      ctx.fillText(String(v), PAD.l - 6, Y(v) + 4)
    }
    ctx.textAlign = 'center'
    for (let i = 0; i <= 4; i++) {
      const s = i / 4
      ctx.beginPath(); ctx.moveTo(X(s), Y(0)); ctx.lineTo(X(s), Y(top)); ctx.stroke()
      ctx.fillText(`${i * 25}%`, X(s), h - 7)
    }
    ctx.textAlign = 'left'
    ctx.fillText('°/s', 4, 11)
    const plot = (V: Values, ax: Axis, col: string, dash: number[], lw: number) => {
      ctx.strokeStyle = col; ctx.lineWidth = lw; ctx.setLineDash(dash); ctx.beginPath()
      for (let i = 0; i <= 100; i++) {
        const s = i / 100, y = Y(axisRate(V, ax, s))
        if (i === 0) ctx.moveTo(X(s), y); else ctx.lineTo(X(s), y)
      }
      ctx.stroke(); ctx.setLineDash([])
    }
    plot(defaults, 'roll', C.mute, [5, 4], 1.5)
    for (const ax of [...AXES].reverse()) plot(values, ax, AXIS_COL[ax], [], 2)
    if (hover !== null) {
      ctx.strokeStyle = C.axis; ctx.lineWidth = 1
      ctx.beginPath(); ctx.moveTo(X(hover), Y(0)); ctx.lineTo(X(hover), Y(top)); ctx.stroke()
      for (const ax of AXES) {
        ctx.fillStyle = AXIS_COL[ax]
        ctx.beginPath(); ctx.arc(X(hover), Y(axisRate(values, ax, hover)), 3.5, 0, Math.PI * 2); ctx.fill()
      }
    }
  }, [values, defaults, top, gstep, hover])

  const onMove = (e: PointerEvent<HTMLCanvasElement>) => {
    const r = e.currentTarget.getBoundingClientRect()
    const s = (e.clientX - r.left - PAD.l) / Math.max(1, r.width - PAD.l - PAD.r)
    setHover(Math.max(0, Math.min(1, s)))
  }
  const at = hover ?? 1
  return (
    <div>
      <canvas ref={ref} className="block h-56 w-full touch-none 2xl:h-64" role="img"
        aria-label={t('dr_curve_aria', { r: Math.round(maxes[0]), p: Math.round(maxes[1]), y: Math.round(maxes[2]) })}
        onPointerMove={onMove} onPointerDown={onMove} onPointerLeave={() => setHover(null)} />
      <div className="mt-1.5 flex flex-wrap items-center gap-x-4 gap-y-1 text-xs text-fg-mute" aria-live="off">
        <span className="num text-fg-2">{t('dr_stick')} {Math.round(at * 100)}%</span>
        {AXES.map((ax) => (
          <span key={ax} className="inline-flex items-center gap-1.5">
            <i className="inline-block h-0.5 w-4 rounded" style={{ background: AXIS_COL[ax] }} aria-hidden />
            {t(`dr_${ax}`)} <b className="num font-medium text-fg">{Math.round(axisRate(values, ax, at))}°/s</b>
          </span>
        ))}
        <span className="inline-flex items-center gap-1.5">
          <i className="inline-block w-4 border-t-2 border-dashed border-fg-mute" aria-hidden />{t('dr_default_curve')}
        </span>
      </div>
    </div>
  )
}

/* -------------------------------------------------------- helpers */
/** Two-click confirmation. / 2 回押しで確定 */
function useArm(ms = 3500) {
  const [armed, setArmed] = useState<string | null>(null)
  useEffect(() => { if (!armed) return; const id = setTimeout(() => setArmed(null), ms); return () => clearTimeout(id) }, [armed, ms])
  return [armed, setArmed] as const
}

function MaxLine({ m }: { m: Record<Axis, number> }) {
  return (
    <span className="num block whitespace-nowrap text-[11px] font-normal opacity-80" title="max °/s (roll · pitch · yaw)">
      R {Math.round(m.roll)} · P {Math.round(m.pitch)} · Y {Math.round(m.yaw)}
    </span>
  )
}

/* -------------------------------------------------------------- page */
export default function DroneRatesSection() {
  const t = useT()
  const { lang } = useLang()
  const [info, setInfo] = useState<DrInfo | null>(null)
  const [values, setValues] = useState<Values>({})
  const pending = useRef<Values>({})
  const [pname, setPname] = useState('')
  const [msg, setMsg] = useState('')
  const [armDel, setArmDel] = useArm()
  const [armRep, setArmRep] = useArm()
  const [armReset, setArmReset] = useArm()

  const saver = useSaver<DrInfo>('/api/drone_rates', (d) => {
    if (!d?.params) return
    setInfo(d)
    if (!saver.editing() && !Object.keys(pending.current).length) setValues(d.values)
  })
  const { busy } = saver
  const { data, error } = usePoll<DrInfo>('/api/drone_rates', 1000)
  useEffect(() => {
    if (!data?.params) return
    setInfo(data)
    if (!busy() && !Object.keys(pending.current).length) setValues(data.values)
  }, [data, busy])

  const set = (k: string, v: number) => {
    setValues((o) => ({ ...o, [k]: v }))
    pending.current = { ...pending.current, [k]: v }
    saver.schedule((): DrPost => { const vals = pending.current; pending.current = {}; return { values: vals } }, 200)
  }
  /** An explicit action: what waits goes with it (not with a preset load). */
  const act = async (body: DrPost) => {
    saver.cancel()
    const vals = pending.current
    pending.current = {}
    const r = await saver.post(Object.keys(vals).length && !body.preset && !body.reset ? { values: vals, ...body } : body)
    if (r?.values) setValues(r.values)
    return r
  }
  const savePreset = async () => {
    const name = pname.trim()
    if (!name) { setMsg(t('dr_name_need')); return }
    if (info?.user_presets.some((p) => p.key === name) && armRep !== name) { setArmRep(name); return }
    setArmRep(null)
    const d = await act({ save_preset: name })
    setMsg(d?.error ? d.error : d ? `${t('dr_saved')} ${name}` : saver.error ?? t('s_failed'))
    if (d && !d.error) setPname('')
  }
  const delPreset = async (name: string) => {
    if (armDel !== name) { setArmDel(name); return }
    setArmDel(null)
    const d = await act({ delete_preset: name })
    if (d) setMsg(`${t('dr_deleted')}: ${name}`)
  }
  const reset = async () => {
    if (armReset !== 'all') { setArmReset('all'); return }
    setArmReset(null)
    const d = await act({ reset: true })
    if (d) setMsg(t('dr_reset_done'))
  }

  if (!info) return <EmptyState>{error ? t('s_offline') : t('dr_wait')}</EmptyState>
  const P = Object.fromEntries(info.params.map((p) => [p.key, p])) as Record<string, DrParam>
  const label = (x: { en: string; ja: string }) => (lang === 'ja' ? x.ja : x.en)
  const editing = saver.state === 'pending'
  const active = editing ? null : info.preset
  const activeLabel = active === null || active === 'custom'
    ? t('dr_custom')
    : label(info.presets.find((p) => p.key === active) ?? info.user_presets.find((p) => p.key === active) ?? { en: active, ja: active })
  const row = (k: string, lbl?: string) => P[k] && (
    <Row key={k} p={P[k]} label={lbl} value={values[k] ?? info.defaults[k]} def={info.defaults[k]} onChange={(v) => set(k, v)} />
  )
  const groupCard = (key: string) => {
    const g = info.groups.find((x) => x.key === key)
    const ps = info.params.filter((p) => p.group === key)
    if (!g || !ps.length) return null
    return (
      <Card key={key} title={label(g)}>
        <div className="-mt-1">{ps.map((p) => row(p.key))}</div>
      </Card>
    )
  }
  const presetBtn = (p: DrPreset, user: boolean) => {
    const on = active === p.key
    return (
      <Button key={p.key} variant={on ? 'primary' : 'secondary'} aria-pressed={on}
        className={cn('h-auto flex-col items-start gap-0.5 px-3 py-2 text-left', user && 'rounded-r-none')}
        onClick={() => act({ preset: p.key })}>
        <span className="inline-flex items-center gap-1.5 text-sm">
          {on && <Check className="h-3.5 w-3.5" aria-hidden />}{label(p)}
        </span>
        <MaxLine m={p.max_dps} />
      </Button>
    )
  }

  return (
    <div className="space-y-4">
      <p className="max-w-3xl text-sm text-fg-mute">{t('dr_intro')}</p>
      <div className="grid gap-4 xl:grid-cols-[minmax(0,5fr)_minmax(0,6fr)]">
        <Card title={t('dr_card_presets')} actions={<SaveBadge state={saver.state} error={saver.error} />}>
          <div className="flex flex-wrap items-baseline gap-2 text-sm">
            <span className="text-fg-mute">{t('dr_active')}:</span>
            <b className="text-fg">{activeLabel}</b>
            <span className="num text-xs text-fg-mute">
              (R {maxOf(values, 'roll')} · P {maxOf(values, 'pitch')} · Y {maxOf(values, 'yaw')} °/s)
            </span>
          </div>
          <div>
            <div className="mb-1.5 text-xs text-fg-mute">{t('dr_builtin')}</div>
            <div className="grid grid-cols-2 gap-2 sm:grid-cols-3 xl:grid-cols-2 2xl:grid-cols-3" role="group" aria-label={t('dr_builtin')}>
              {info.presets.map((p) => presetBtn(p, false))}
            </div>
          </div>
          {info.user_presets.length > 0 && (
            <div>
              <div className="mb-1.5 text-xs text-fg-mute">{t('dr_user')}</div>
              <div className="flex flex-wrap gap-2" role="group" aria-label={t('dr_user')}>
                {info.user_presets.map((p) => (
                  <span key={p.key} className="inline-flex">
                    {presetBtn(p, true)}
                    <Button variant={armDel === p.key ? 'danger' : 'secondary'} className="h-auto rounded-l-none border-l-0 px-2"
                      aria-label={`${t('dr_del_q')} "${p.key}"`} title={t('dr_del_q')} onClick={() => delPreset(p.key)}>
                      {armDel === p.key ? t('dr_del_sure', { p: p.key }) : <X className="h-3.5 w-3.5" aria-hidden />}
                    </Button>
                  </span>
                ))}
              </div>
            </div>
          )}
          <form className="flex flex-wrap items-end gap-2" onSubmit={(e) => { e.preventDefault(); void savePreset() }}>
            <div className="min-w-40 flex-1">
              <TextInput label={t('dr_save_ph')} value={pname} onChange={(v) => { setPname(v.slice(0, 40)); setArmRep(null) }} />
            </div>
            <Button type="submit" variant={armRep ? 'danger' : 'secondary'} className="mb-1">
              <Save className="h-4 w-4" aria-hidden />{armRep ? t('dr_replace_sure', { p: armRep }) : t('dr_save')}
            </Button>
            <Button type="button" variant={armReset ? 'danger' : 'ghost'} className="mb-1" onClick={() => void reset()}>
              <RotateCcw className="h-4 w-4" aria-hidden />{armReset ? t('dr_reset_sure') : t('dr_reset')}
            </Button>
          </form>
          <div className="min-h-4 text-xs text-fg-mute" role="status" aria-live="polite">{msg || info.error || t('dr_save_h')}</div>
        </Card>
        <Card title={t('dr_card_curve')} footer={t('dr_curve_h')}>
          <RateCurve values={values} defaults={info.defaults} />
        </Card>
      </div>
      <div className="grid gap-4 lg:grid-cols-3">
        {AXES.map((ax) => (
          <Card key={ax} title={t(`dr_${ax}`)}
            actions={<span className="num text-xs text-fg-2">{t('dr_max', { v: maxOf(values, ax) })}</span>}>
            <div className="-mt-1">
              {row(`${ax}_rc_rate`, t('dr_rc'))}
              {row(`${ax}_super_rate`, t('dr_super'))}
              {row(`${ax}_expo`, t('dr_expo'))}
            </div>
          </Card>
        ))}
      </div>
      <p className="text-xs text-fg-mute">{t('dr_modes_h')}</p>
      <div className="grid gap-4 lg:grid-cols-3">
        {groupCard('acro')}
        {groupCard('angle')}
        <div className="space-y-4">{groupCard('sticks')}{groupCard('camera')}</div>
      </div>
    </div>
  )
}
