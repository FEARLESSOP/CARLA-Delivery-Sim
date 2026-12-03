// Run detail drawer: status and progress, parameters, the exported figures (PNG), downloads (zip,
// LaTeX report) and the log tail; Stop for a running run (asks first), "Analyse" opens it below.
// 実行の詳細（引き出し）：状態・進行・図・ダウンロード・ログ。実行中は停止（確認あり）。
import { useEffect, useRef, useState } from 'react'
import { Download, FileText, Square, X } from 'lucide-react'
import { useT } from '@/lib/i18n'
import { Badge, Bar, Button, EmptyState, KV } from '@/components/ui'
import { api, fileUrl, MOCK, useLoad, zipUrl } from './api'
import { methodIndex, STATUS_TONE } from './common'
import { ConfirmDialog } from './RunSetup'
import { fmtBytes, fmtSecs, isActive, isNum, type Study } from './types'

export default function RunDrawer({ id, study, onClose, onAnalyse, onChanged }: {
  id: string; study: Study; onClose: () => void; onAnalyse: (id: string) => void; onChanged: () => void
}) {
  const t = useT()
  const [active, setActive] = useState(true)
  const { data: d, error, refresh } = useLoad(`drawer:${id}`, () => api.run(id), active ? 3000 : 0)
  useEffect(() => { if (d) setActive(isActive(d.status)) }, [d])
  const [askStop, setAskStop] = useState(false)
  const [stopErr, setStopErr] = useState<string | null>(null)
  const [big, setBig] = useState<string | null>(null)
  const panel = useRef<HTMLDivElement>(null)
  const idx = methodIndex(study)
  useEffect(() => { panel.current?.focus() }, [])
  useEffect(() => {
    const k = (e: KeyboardEvent) => { if (e.key === 'Escape' && !askStop) { if (big) setBig(null); else onClose() } }
    window.addEventListener('keydown', k)
    return () => window.removeEventListener('keydown', k)
  }, [onClose, askStop, big])
  const log = Array.isArray(d?.log_tail) ? d!.log_tail.join('\n') : d?.log_tail ?? ''
  const stop = async () => {
    setAskStop(false); setStopErr(null)
    try { await api.stop(id); refresh(); onChanged() } catch (e) { setStopErr(e instanceof Error ? e.message : String(e)) }
  }
  const worldLabel = (w: string) => (w === 'practice' ? t('rs_w_practice') : study.worlds.find((x) => x.id === w)?.label ?? w)

  return (
    <div className="fixed inset-0 z-40 flex justify-end bg-black/50" onClick={onClose}>
      <div ref={panel} tabIndex={-1} role="dialog" aria-modal aria-labelledby="rs-drawer-title" onClick={(e) => e.stopPropagation()}
        className="flex h-full w-full max-w-2xl flex-col gap-4 overflow-y-auto border-l border-line-strong bg-surface p-5 shadow-[var(--shadow-card)] outline-none">
        <div className="flex items-start gap-3">
          <div className="min-w-0 flex-1">
            <h2 id="rs-drawer-title" className="text-lg font-semibold text-fg">{d?.name ?? id}</h2>
            <p className="num break-all text-[11px] text-fg-mute">{id}</p>
          </div>
          <button type="button" onClick={onClose} aria-label={t('rs_close')} className="grid h-9 w-9 place-items-center rounded-lg text-fg-mute hover:bg-muted hover:text-fg">
            <X className="h-5 w-5" aria-hidden />
          </button>
        </div>
        {error && <p className="text-sm text-danger" role="alert">{t('rs_run_error', { e: error })}</p>}
        {!d && !error && <EmptyState>{t('rs_loading')}</EmptyState>}
        {d && <>
          <div className="flex flex-col gap-2 rounded-xl border border-line bg-card/70 p-4">
            <div className="flex flex-wrap items-center gap-2">
              <Badge tone={STATUS_TONE[d.status]} dot>{t(`rs_s_${d.status}`)}</Badge>
              <span className="inline-flex rounded-full border border-line-strong px-2 py-0.5 text-xs text-fg-2">{t(`rs_type_${d.type}`)}</span>
              <span className="text-xs text-fg-2">{worldLabel(d.world)}</span>
              {d.read_only && <span className="text-xs text-fg-mute">{t('rs_read_only')}</span>}
            </div>
            {isNum(d.progress) && <div className="flex items-center gap-3">
              <div className="flex-1"><Bar value={d.progress} tone={d.status === 'failed' ? 'bad' : d.status === 'done' ? 'good' : 'info'} label={t('rs_progress')} /></div>
              <span className="num text-xs text-fg-2">{Math.round(d.progress * 100)} %</span>
            </div>}
            <div className="grid grid-cols-1 gap-x-6 sm:grid-cols-2">
              {isActive(d.status) && <KV k={t('rs_eta_k')} v={fmtSecs(d.eta_s)} />}
              <KV k={t('rs_c_seeds')} v={typeof d.seeds === 'number' ? (d.seeds_detail ? `${d.seeds} (${d.seeds_detail})` : d.seeds) : '–'} />
              <KV k={t('rs_c_size')} v={fmtBytes(d.size_bytes)} />
              {isNum(d.sim_time_s) && <KV k={t('rs_simtime')} v={fmtSecs(d.sim_time_s)} />}
              {isNum(d.created) && <KV k={t('rs_created')} v={new Date(d.created * 1000).toLocaleString()} mono={false} />}
            </div>
            <div className="flex flex-wrap gap-x-3 gap-y-1">
              {d.methods.map((m) => <span key={m} className="inline-flex items-center gap-1 text-xs text-fg-2" title={idx[m]?.m.name}>
                <i className="h-2.5 w-2.5 rounded-sm" style={{ background: idx[m]?.color }} aria-hidden />{m} · {idx[m]?.m.name ?? ''}</span>)}
            </div>
            {d.params && Object.keys(d.params).length > 0 && (
              <details className="text-xs text-fg-2"><summary className="cursor-pointer text-fg-mute">{t('rs_params')}</summary>
                <pre className="num mt-1 overflow-x-auto rounded bg-bg p-2 text-[11px]">{JSON.stringify(d.params, null, 1)}</pre></details>
            )}
            <div className="flex flex-wrap gap-2 pt-1">
              <Button size="sm" variant="primary" onClick={() => onAnalyse(id)}>{t('rs_analyse')}</Button>
              {isActive(d.status) && !d.read_only && <Button size="sm" variant="danger" onClick={() => setAskStop(true)}><Square className="h-3.5 w-3.5" aria-hidden />{t('rs_stop')}</Button>}
              {!MOCK && <a href={zipUrl(id)} className="inline-flex h-8 items-center gap-1.5 rounded-lg border border-line px-2.5 text-xs text-fg-2 hover:border-accent hover:text-accent">
                <Download className="h-3.5 w-3.5" aria-hidden />{t('rs_zip')}</a>}
              {!MOCK && d.report?.tex && <a href={fileUrl(id, d.report.tex, true)} className="inline-flex h-8 items-center gap-1.5 rounded-lg border border-line px-2.5 text-xs text-fg-2 hover:border-accent hover:text-accent">
                <FileText className="h-3.5 w-3.5" aria-hidden />{t('rs_tex')}</a>}
              {MOCK && <span className="text-[11px] text-fg-mute">{t('rs_mock_files')}</span>}
            </div>
            {stopErr && <p className="text-xs text-danger" role="alert">{stopErr}</p>}
          </div>

          <section className="flex flex-col gap-2">
            <h3 className="text-[11px] font-semibold uppercase tracking-[0.12em] text-fg-mute">{t('rs_figures')}</h3>
            {!(d.figures ?? []).length ? <EmptyState>{isActive(d.status) ? t('rs_fig_wait') : t('rs_fig_none')}</EmptyState> : (
              <div className="grid grid-cols-1 gap-3 sm:grid-cols-2">
                {(d.figures ?? []).map((f) => (
                  <figure key={f.name} className="flex flex-col gap-1.5 rounded-lg border border-line bg-card/60 p-2">
                    {MOCK ? <div className="grid h-32 place-items-center rounded bg-muted text-xs text-fg-mute">{f.file}</div>
                      : <button type="button" onClick={() => setBig(f.file)} aria-label={t('rs_fig_zoom', { n: f.title ?? f.name })}>
                          <img src={fileUrl(id, f.file)} alt={f.title ?? f.name} loading="lazy" className="max-h-48 w-full rounded bg-white object-contain" /></button>}
                    <figcaption className="flex items-center justify-between gap-2 text-xs text-fg-2">
                      <span className="truncate">{f.title ?? f.name}</span>
                      {!MOCK && <a href={fileUrl(id, f.file, true)} className="shrink-0 text-fg-mute hover:text-accent">PNG ↓</a>}
                    </figcaption>
                  </figure>
                ))}
              </div>
            )}
            {(d.report?.files ?? []).length > 0 && !MOCK && (
              <ul className="flex flex-wrap gap-x-3 gap-y-1 text-[11px]">
                {(d.report?.files ?? []).map((f) => <li key={f}><a className="num text-fg-mute hover:text-accent" href={fileUrl(id, f, true)}>{f}</a></li>)}
              </ul>
            )}
          </section>

          <section className="flex flex-col gap-2">
            <h3 className="text-[11px] font-semibold uppercase tracking-[0.12em] text-fg-mute">{t('rs_log')}</h3>
            {log ? <pre className="num max-h-72 overflow-auto whitespace-pre-wrap rounded-lg border border-line bg-bg p-3 text-[11px] leading-relaxed text-fg-2">{log}</pre>
              : <EmptyState>{t('rs_log_none')}</EmptyState>}
          </section>
        </>}
      </div>
      {big && (
        <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/80 p-4" onClick={(e) => { e.stopPropagation(); setBig(null) }} role="dialog" aria-modal aria-label={big}>
          <img src={fileUrl(id, big)} alt={big} className="max-h-full max-w-full rounded bg-white" />
        </div>
      )}
      {askStop && <div onClick={(e) => e.stopPropagation()}>
        <ConfirmDialog danger title={t('rs_stop_title')} body={t('rs_stop_body')} confirm={t('rs_stop')} cancel={t('rs_cancel')} onCancel={() => setAskStop(false)} onConfirm={stop} />
      </div>}
    </div>
  )
}
