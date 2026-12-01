// Analysis figures of a study on the results pages: each one an interactive, responsive chart drawn
// from the numbers the Python figure script plotted (rl_delivery/figures.py, index.json "chart"), with
// its caption, and a "Figure file" button that opens the publication figure itself (English and
// Japanese, PNG 300 dpi and EPS) for viewing and download. "Download all" (zip) and a rebuild from the
// current results. Data: /rl/figures/<study>.
// 研究の分析図：Python が描いた数値から作る対話的な図（画面幅に合わせる）と説明、「図ファイル」で論文用の
// 図（英語・日本語、PNG・EPS）を表示・保存。一括 zip と最新結果での作り直し。
import { useCallback, useEffect, useState } from 'react'
import '@/i18n/figures'
import { useLang, useT } from '@/lib/i18n'
import { Badge, Button, EmptyState } from '@/components/ui'
import { FigureChart, type ChartSpec } from './charts'

type Lang = 'en' | 'ja'
type PerLang<T> = Partial<Record<Lang, T>>
interface Files { png: string; eps: string }
interface Fig { name: string; title: PerLang<string>; caption?: PerLang<string>; section?: PerLang<string>; source?: string
  files?: PerLang<Files>; chart?: PerLang<ChartSpec>; skipped?: string }
interface Index { title?: string; generated?: string; figures?: Fig[]; method_note?: PerLang<string>; running?: boolean; log?: string; error?: string }

export default function FigureGallery({ study }: { study: 'drone_recovery' | 'minipod_routing' }) {
  const t = useT()
  const { lang } = useLang()
  const [idx, setIdx] = useState<Index | null>(null)
  const [stamp, setStamp] = useState(Date.now())
  const [open, setOpen] = useState<{ f: Fig; l: Lang } | null>(null)
  const load = useCallback(() => {
    fetch(`/rl/figures/${study}`).then((r) => r.json()).then((d: Index) => { setIdx(d); if (!d.running) setStamp(Date.now()) })
      .catch((e) => setIdx({ error: String(e) }))
  }, [study])
  useEffect(() => { load() }, [load])
  useEffect(() => {
    if (!idx?.running) return
    const id = setInterval(load, 3000)
    return () => clearInterval(id)
  }, [idx?.running, load])
  useEffect(() => {
    if (!open) return
    const k = (e: KeyboardEvent) => { if (e.key === 'Escape') setOpen(null) }
    window.addEventListener('keydown', k)
    return () => window.removeEventListener('keydown', k)
  }, [open])
  const pick = <T,>(v: PerLang<T> | undefined): T | undefined => (v ? v[lang as Lang] ?? v.en : undefined)
  const rebuild = () => fetch(`/rl/figures/${study}/build`, { method: 'POST' }).then(() => load())
  const file = (n: string, dl = false) => `/rl/figures/${study}/file/${n}?v=${stamp}${dl ? '&dl=1' : ''}`
  const figs = (idx?.figures ?? []).filter((f) => f.files && pick(f.files))
  const sections = Array.from(new Set(figs.map((f) => pick(f.section) || '')))
  const myLang: Lang = lang === 'ja' ? 'ja' : 'en'

  return (
    <div className="flex flex-col gap-4">
      <div className="flex flex-wrap items-center gap-2">
        <Button variant="primary" size="sm" busy={idx?.running} onClick={rebuild}>{idx?.running ? t('fg_building') : t('fg_rebuild')}</Button>
        <a href={`/rl/figures/${study}/zip`} className="text-xs font-medium text-accent hover:underline">{t('fg_zip')}</a>
        {idx?.generated && <Badge tone="neutral">{t('fg_generated', { t: idx.generated })}</Badge>}
        <span className="text-[11px] text-fg-mute">{t('fg_formats')}</span>
      </div>
      {pick(idx?.method_note) && <p className="max-w-[100ch] text-[11px] text-fg-mute">{t('fg_method')} {pick(idx?.method_note)}</p>}
      {idx?.log && <pre className="max-h-32 overflow-auto rounded bg-bg-2 p-2 text-[11px] text-danger">{idx.log}</pre>}
      {!figs.length && <EmptyState>{idx?.running ? t('fg_building') : t('fg_none')}</EmptyState>}
      {sections.map((sec) => (
        <div key={sec} className="flex flex-col gap-3">
          {sec && <h3 className="text-sm font-semibold uppercase tracking-wide text-fg-mute">{sec}</h3>}
          <div className="grid grid-cols-1 gap-4 2xl:grid-cols-2">
            {figs.filter((f) => (pick(f.section) || '') === sec).map((f) => {
              const chart = pick(f.chart)
              return (
                <figure key={f.name} className="flex min-w-0 flex-col gap-3 rounded-xl border border-line bg-card-2/40 p-4">
                  <div className="flex flex-wrap items-start justify-between gap-2">
                    <figcaption className="text-sm font-semibold text-fg">{pick(f.title)}</figcaption>
                    <button type="button" onClick={() => setOpen({ f, l: myLang })}
                      className="inline-flex shrink-0 items-center gap-1.5 rounded-md border border-line px-2 py-1 text-[11px] text-fg-2 hover:border-accent hover:text-accent"
                      title={t('fg_file_title')}>
                      <svg width="12" height="12" viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="2" aria-hidden><path d="M14 3H6a2 2 0 0 0-2 2v14a2 2 0 0 0 2 2h12a2 2 0 0 0 2-2V9z" /><path d="M14 3v6h6" /></svg>
                      {t('fg_file')}
                    </button>
                  </div>
                  {chart ? <FigureChart spec={chart} />
                    : <img src={file(pick(f.files)!.png)} alt={pick(f.title)} className="mx-auto max-h-[380px] w-auto max-w-full rounded bg-white object-contain" loading="lazy" />}
                  {pick(f.caption) && <p className="text-xs leading-relaxed text-fg-2">{pick(f.caption)}</p>}
                  {f.source && <p className="font-mono text-[10px] text-fg-mute">{t('fg_source')} {f.source}</p>}
                </figure>
              )
            })}
          </div>
        </div>
      ))}
      {(idx?.figures ?? []).filter((f) => f.skipped).map((f) => (
        <p key={f.name} className="text-[11px] text-fg-mute">{t('fg_skipped', { n: pick(f.title) ?? f.name, w: f.skipped ?? '' })}</p>
      ))}
      {open && open.f.files && (
        <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/75 p-4" onClick={() => setOpen(null)} role="dialog" aria-modal>
          <div className="flex max-h-full w-full max-w-6xl flex-col gap-3 overflow-auto rounded-xl bg-card p-4" onClick={(e) => e.stopPropagation()}>
            <div className="flex flex-wrap items-center justify-between gap-3">
              <span className="text-sm font-semibold text-fg">{open.f.title[open.l] ?? pick(open.f.title)}</span>
              <span className="flex flex-wrap items-center gap-2 text-xs">
                {(['en', 'ja'] as Lang[]).filter((l) => open.f.files?.[l]).map((l) => (
                  <button key={l} type="button" onClick={() => setOpen({ f: open.f, l })}
                    className={`rounded-md px-2 py-1 ${open.l === l ? 'bg-accent text-bg' : 'border border-line text-fg-2 hover:text-fg'}`}>{l === 'en' ? 'EN' : '日本語'}</button>
                ))}
                <a className="rounded-md border border-line px-2 py-1 text-fg-2 hover:text-accent" href={file(open.f.files[open.l]!.png, true)}>PNG ↓</a>
                <a className="rounded-md border border-line px-2 py-1 text-fg-2 hover:text-accent" href={file(open.f.files[open.l]!.eps, true)}>EPS ↓</a>
                <a className="rounded-md border border-line px-2 py-1 text-fg-2 hover:text-accent" href={file(open.f.files[open.l]!.png)} target="_blank" rel="noopener">{t('fg_newtab')}</a>
                <button type="button" className="rounded-md px-2 py-1 text-fg-mute hover:text-fg" onClick={() => setOpen(null)}>{t('fg_close')} ✕</button>
              </span>
            </div>
            <div className="rounded-lg bg-white p-3">
              <img src={file(open.f.files[open.l]!.png)} alt={open.f.title[open.l] ?? ''} className="w-full" />
            </div>
            {open.f.caption?.[open.l] && <p className="text-xs text-fg-2">{open.f.caption[open.l]}</p>}
            <p className="font-mono text-[10px] text-fg-mute">{open.f.files[open.l]!.png} · {open.f.files[open.l]!.eps}</p>
          </div>
        </div>
      )}
    </div>
  )
}
