// Results list: every run of the study (newest first) plus the imported published data, with a
// name search, a type filter, sortable "Last changed" / "Size", and a status badge with progress.
// 結果一覧：検索・種類の絞り込み・並べ替え・進行状況つきの状態表示。
import { useMemo, useState } from 'react'
import { ArrowDown, ArrowUp, BarChart3, Search } from 'lucide-react'
import { useT } from '@/lib/i18n'
import { Badge, Bar, EmptyState, Segmented } from '@/components/ui'
import { cn } from '@/lib/utils'
import { methodIndex, STATUS_TONE } from './common'
import { fmtBytes, fmtSecs, isActive, isNum, type RunEntry, type Study } from './types'

type Filter = 'all' | 'multiseed' | 'comparison' | 'single' | 'study'
type SortKey = 'updated' | 'size'

function when(t: number | null | undefined, lang: string): string {
  if (!isNum(t)) return '–'
  return new Date(t * 1000).toLocaleString(lang === 'ja' ? 'ja-JP' : 'en-GB', { year: 'numeric', month: 'short', day: 'numeric', hour: '2-digit', minute: '2-digit' })
}

export default function ResultsList({ study, runs, loading, error, lang, onOpen, onAnalyse }: {
  study: Study; runs: RunEntry[]; loading: boolean; error: string | null; lang: string
  onOpen: (id: string) => void; onAnalyse: (id: string) => void
}) {
  const t = useT()
  const [q, setQ] = useState('')
  const [filter, setFilter] = useState<Filter>('all')
  const [sort, setSort] = useState<{ k: SortKey; desc: boolean }>({ k: 'updated', desc: true })
  const idx = methodIndex(study)
  const count = (f: Filter) => (f === 'all' ? runs.length : runs.filter((r) => r.type === f).length)
  const rows = useMemo(() => {
    const s = q.trim().toLowerCase()
    const list = runs.filter((r) => (filter === 'all' || r.type === filter) && (!s || r.name.toLowerCase().includes(s) || r.id.toLowerCase().includes(s)))
    const val = (r: RunEntry) => (sort.k === 'updated' ? r.updated ?? r.created ?? 0 : r.size_bytes ?? -1)
    return [...list].sort((a, b) => (sort.desc ? val(b) - val(a) : val(a) - val(b)))
  }, [runs, q, filter, sort])
  const worldLabel = (id: string) => {
    const w = study.worlds.find((x) => x.id === id)
    return id === 'practice' ? t('rs_w_practice') : id === 'carla' ? 'CARLA' : w?.label ?? id
  }
  const SortTh = ({ k, children }: { k: SortKey; children: React.ReactNode }) => {
    const on = sort.k === k
    return (
      <th scope="col" aria-sort={on ? (sort.desc ? 'descending' : 'ascending') : 'none'} className="px-3 py-2 text-left font-medium">
        <button type="button" className={cn('inline-flex items-center gap-1 hover:text-fg', on && 'text-fg')}
          onClick={() => setSort((s) => ({ k, desc: s.k === k ? !s.desc : true }))}>
          {children}{on ? (sort.desc ? <ArrowDown className="h-3 w-3" aria-hidden /> : <ArrowUp className="h-3 w-3" aria-hidden />) : null}
        </button>
      </th>
    )
  }
  const filters: { value: Filter; label: string }[] = [
    { value: 'all', label: `${t('rs_f_all')} (${count('all')})` },
    { value: 'multiseed', label: `${t('rs_f_multiseed')} (${count('multiseed')})` },
    { value: 'comparison', label: `${t('rs_f_comparison')} (${count('comparison')})` },
    { value: 'single', label: `${t('rs_f_single')} (${count('single')})` },
    ...(count('study') ? [{ value: 'study' as Filter, label: `${t('rs_f_study')} (${count('study')})` }] : []),
  ]

  return (
    <div className="flex flex-col gap-3">
      <div className="flex flex-wrap items-center gap-3">
        <label className="relative min-w-[220px] flex-1 sm:max-w-sm">
          <span className="sr-only">{t('rs_search')}</span>
          <Search className="pointer-events-none absolute left-3 top-1/2 h-4 w-4 -translate-y-1/2 text-fg-mute" aria-hidden />
          <input type="search" value={q} onChange={(e) => setQ(e.target.value)} placeholder={t('rs_search')}
            className="h-10 w-full rounded-lg border border-line bg-surface pl-9 pr-3 text-sm text-fg outline-none focus:border-accent" />
        </label>
        <Segmented size="sm" label={t('rs_filter')} value={filter} onChange={setFilter} options={filters} />
        {loading && <span className="text-xs text-fg-mute">{t('rs_loading')}</span>}
      </div>
      {error && <p className="text-xs text-danger" role="alert">{t('rs_runs_error', { e: error })}</p>}
      {!rows.length ? <EmptyState>{runs.length ? t('rs_no_match') : t('rs_no_runs')}</EmptyState> : (
        <div className="overflow-x-auto rounded-xl border border-line">
          <table className="w-full min-w-[920px] border-collapse text-sm">
            <thead className="bg-card-2/60 text-xs text-fg-mute">
              <tr>
                <th scope="col" className="px-3 py-2 text-left font-medium">{t('rs_c_result')}</th>
                <th scope="col" className="px-3 py-2 text-left font-medium">{t('rs_c_type')}</th>
                <th scope="col" className="px-3 py-2 text-left font-medium">{t('rs_c_world')}</th>
                <th scope="col" className="px-3 py-2 text-right font-medium">{t('rs_c_seeds')}</th>
                <SortTh k="updated">{t('rs_c_changed')}</SortTh>
                <SortTh k="size">{t('rs_c_size')}</SortTh>
                <th scope="col" className="px-3 py-2 text-left font-medium">{t('rs_c_methods')}</th>
                <th scope="col" className="px-3 py-2 text-left font-medium">{t('rs_c_status')}</th>
                <th scope="col" className="px-3 py-2"><span className="sr-only">{t('rs_analyse')}</span></th>
              </tr>
            </thead>
            <tbody>
              {rows.map((r) => (
                <tr key={r.id} className="border-t border-line hover:bg-card-2/40">
                  <td className="max-w-[320px] px-3 py-2.5">
                    <button type="button" onClick={() => onOpen(r.id)} title={r.id}
                      className="block max-w-full truncate text-left font-medium text-fg underline decoration-line-strong underline-offset-4 hover:text-accent hover:decoration-accent">
                      {r.name}
                    </button>
                    {r.read_only && <span className="text-[11px] text-fg-mute">{t('rs_read_only')}</span>}
                  </td>
                  <td className="px-3 py-2.5">
                    <span className="inline-flex rounded-full border border-line-strong px-2 py-0.5 text-xs text-fg-2">{t(`rs_type_${r.type}`)}</span>
                  </td>
                  <td className="px-3 py-2.5 text-fg-2">{worldLabel(r.world)}</td>
                  <td className="num px-3 py-2.5 text-right text-fg-2" title={r.seeds_detail}>{typeof r.seeds === 'number' ? r.seeds : '–'}</td>
                  <td className="num px-3 py-2.5 text-xs text-fg-2">{when(r.updated, lang)}</td>
                  <td className="num px-3 py-2.5 text-xs text-fg-2">{fmtBytes(r.size_bytes)}</td>
                  <td className="px-3 py-2.5">
                    <span className="flex max-w-[260px] flex-wrap gap-x-2 gap-y-1">
                      {r.methods.map((m) => (
                        <span key={m} className="inline-flex items-center gap-1 text-xs text-fg-2" title={idx[m]?.m.name ?? m}>
                          <i className="h-2.5 w-2.5 rounded-sm" style={{ background: idx[m]?.color ?? 'currentColor' }} aria-hidden />{m}
                        </span>
                      ))}
                    </span>
                  </td>
                  <td className="min-w-[140px] px-3 py-2.5">
                    <div className="flex flex-col gap-1">
                      <Badge tone={STATUS_TONE[r.status]} dot>{t(`rs_s_${r.status}`)}{isActive(r.status) && isNum(r.progress) ? ` ${Math.round(r.progress * 100)} %` : ''}</Badge>
                      {isActive(r.status) && <>
                        <Bar value={r.progress ?? 0} tone="info" label={t('rs_progress')} />
                        {isNum(r.eta_s) && <span className="num text-[11px] text-fg-mute">{t('rs_eta', { t: fmtSecs(r.eta_s) })}</span>}
                      </>}
                    </div>
                  </td>
                  <td className="px-3 py-2.5 text-right">
                    <button type="button" onClick={() => onAnalyse(r.id)} aria-label={t('rs_analyse_run', { n: r.name })} title={t('rs_analyse')}
                      className="inline-flex h-8 items-center gap-1 rounded-md border border-line px-2 text-xs text-fg-2 hover:border-accent hover:text-accent">
                      <BarChart3 className="h-3.5 w-3.5" aria-hidden />{t('rs_analyse')}
                    </button>
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      )}
    </div>
  )
}
