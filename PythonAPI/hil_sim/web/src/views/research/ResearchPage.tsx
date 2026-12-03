// Research page (/research, research.html): one page for every paper study. Study tabs come from
// /rl/studies (?study=<id> preselects); each study has a run setup, a results list (polled every
// 5 s while anything runs) and an analysis view; a drawer shows one run. ?mock=1 = mock data.
// 研究ページ：論文ごとのタブ（/rl/studies）、実行設定・結果一覧・分析、実行の詳細。?mock=1 で模擬データ。
import { useCallback, useEffect, useMemo, useState } from 'react'
import { ArrowLeft, FlaskConical } from 'lucide-react'
import '@/i18n/research'
import { useLang, useT } from '@/lib/i18n'
import { Badge, EmptyState, Segmented } from '@/components/ui'
import { cn } from '@/lib/utils'
import { api, MOCK, useLoad } from './api'
import Analysis from './Analysis'
import ResultsList from './ResultsList'
import RunDrawer from './RunDrawer'
import RunSetup from './RunSetup'
import { isActive } from './types'

function urlStudy(): string | null {
  try { return new URLSearchParams(window.location.search).get('study') } catch { return null }
}

function setUrl(study: string) {
  const u = new URL(window.location.href)
  u.searchParams.set('study', study)
  window.history.replaceState(null, '', u.toString())
}

/** Decorative map band behind the header: streets and blocks drawn as lines (static, no animation). */
function MapBand() {
  return (
    <svg className="pointer-events-none absolute inset-0 h-full w-full opacity-[0.22]" aria-hidden preserveAspectRatio="xMidYMid slice" viewBox="0 0 1200 220">
      <defs>
        <pattern id="rs-blocks" width="60" height="60" patternUnits="userSpaceOnUse" patternTransform="rotate(-8)">
          <rect x="6" y="6" width="48" height="48" rx="4" fill="none" stroke="var(--color-line-strong)" strokeWidth="1" />
        </pattern>
      </defs>
      <rect width="1200" height="220" fill="url(#rs-blocks)" />
      <path d="M-20 160 C 200 120, 380 190, 600 130 S 980 60, 1220 110" fill="none" stroke="var(--color-accent)" strokeWidth="3" />
      <path d="M140 -10 C 180 80, 120 150, 220 240" fill="none" stroke="var(--color-fg-mute)" strokeWidth="6" />
      <path d="M820 -10 C 760 90, 880 140, 840 240" fill="none" stroke="var(--color-fg-mute)" strokeWidth="6" />
      <path d="M-20 60 L 1220 40" fill="none" stroke="var(--color-fg-mute)" strokeWidth="4" strokeDasharray="14 10" />
      {[[300, 140], [620, 128], [905, 92], [1080, 100]].map(([x, y]) => <circle key={x} cx={x} cy={y} r="6" fill="var(--color-warn)" />)}
    </svg>
  )
}

export default function ResearchPage() {
  const t = useT()
  const { lang, setLang } = useLang()
  const studies = useLoad('studies', api.studies)
  const list = useMemo(() => studies.data ?? [], [studies.data])
  const [studyId, setStudyId] = useState<string | null>(urlStudy())
  const study = list.find((s) => s.id === studyId) ?? list[0] ?? null
  useEffect(() => { if (study && study.id !== studyId) setStudyId(study.id) }, [study, studyId])
  useEffect(() => { if (study) { setUrl(study.id); document.title = `${t('rs_title')} · ${study.short ?? study.id}` } }, [study, t])

  const [anyActive, setAnyActive] = useState(false)
  const runs = useLoad(study ? `runs:${study.id}` : null, () => api.runs(study!.id), anyActive ? 5000 : 30000)
  const runList = useMemo(() => runs.data ?? [], [runs.data])
  useEffect(() => { setAnyActive(runList.some((r) => isActive(r.status))) }, [runList])

  const [source, setSource] = useState<string | null>(null)
  const [drawer, setDrawer] = useState<string | null>(null)
  // default analysis source: the published study data, else the newest finished run / 既定は公開データ
  useEffect(() => {
    if (source && runList.some((r) => r.id === source)) return
    const pick = runList.find((r) => r.type === 'study') ?? runList.find((r) => r.status === 'done') ?? runList[0]
    if (pick) setSource(pick.id)
    else if (runs.data) setSource(null)
  }, [runList, source, runs.data])
  const pickStudy = (id: string) => { setStudyId(id); setSource(null); setDrawer(null) }
  const analyse = useCallback((id: string) => {
    setSource(id); setDrawer(null)
    requestAnimationFrame(() => document.getElementById('rs-analysis')?.scrollIntoView({ behavior: 'smooth', block: 'start' }))
  }, [])
  const started = (id: string) => {
    runs.refresh(); setAnyActive(true); setDrawer(id)
  }

  return (
    <div className="min-h-screen">
      <header className="relative overflow-hidden border-b border-line bg-gradient-to-b from-surface to-bg">
        <MapBand />
        <div className="relative mx-auto flex max-w-[1600px] flex-col gap-4 px-4 pb-0 pt-4">
          <div className="flex flex-wrap items-center gap-3">
            <a href="/" className="inline-flex h-8 items-center gap-1.5 rounded-lg border border-line bg-bg/60 px-2.5 text-xs text-fg-2 hover:text-fg">
              <ArrowLeft className="h-3.5 w-3.5" aria-hidden />{t('rs_back')}
            </a>
            {MOCK && <Badge tone="warn">{t('rs_mock')}</Badge>}
            <div className="ml-auto"><Segmented size="sm" label={t('rs_lang')} value={lang} onChange={setLang}
              options={[{ value: 'en', label: 'EN' }, { value: 'ja', label: '日本語' }]} /></div>
          </div>
          <div className="flex items-start gap-3">
            <span className="grid h-11 w-11 shrink-0 place-items-center rounded-xl bg-accent/15 text-accent"><FlaskConical className="h-6 w-6" aria-hidden /></span>
            <div className="min-w-0">
              <h1 className="text-2xl font-semibold text-fg">{t('rs_title')}</h1>
              <p className="max-w-[90ch] text-sm text-fg-2">{t('rs_sub')}</p>
            </div>
          </div>
          <nav aria-label={t('rs_studies')} className="-mb-px flex gap-1 overflow-x-auto">
            {list.map((s) => (
              <button key={s.id} type="button" onClick={() => pickStudy(s.id)} aria-current={study?.id === s.id ? 'page' : undefined}
                className={cn('whitespace-nowrap rounded-t-lg border border-b-0 px-4 py-2 text-sm transition-colors',
                  study?.id === s.id ? 'border-line bg-bg font-semibold text-fg' : 'border-transparent text-fg-mute hover:text-fg')}>
                {s.short ?? s.title}
              </button>
            ))}
          </nav>
        </div>
      </header>

      <main className="mx-auto flex max-w-[1600px] flex-col gap-8 px-4 py-6">
        {studies.error && <EmptyState>{t('rs_studies_error', { e: studies.error })}</EmptyState>}
        {!studies.data && !studies.error && <EmptyState>{t('rs_loading')}</EmptyState>}
        {studies.data && !list.length && <EmptyState>{t('rs_no_studies')}</EmptyState>}
        {study && <>
          <div>
            <h2 className="text-lg font-semibold text-fg">{study.title}</h2>
            <nav aria-label={t('rs_sections')} className="mt-1 flex flex-wrap gap-3 text-xs">
              <a href="#rs-setup" className="text-accent hover:underline">{t('rs_sec_setup')}</a>
              <a href="#rs-results" className="text-accent hover:underline">{t('rs_sec_results')}</a>
              <a href="#rs-analysis" className="text-accent hover:underline">{t('rs_sec_analysis')}</a>
            </nav>
          </div>
          <section id="rs-setup" aria-labelledby="rs-setup-h" className="scroll-mt-4">
            <h2 id="rs-setup-h" className="mb-3 text-[11px] font-semibold uppercase tracking-[0.14em] text-fg-mute">{t('rs_sec_setup')}</h2>
            <RunSetup key={study.id} study={study} onStarted={started} />
          </section>
          <section id="rs-results" aria-labelledby="rs-results-h" className="scroll-mt-4">
            <h2 id="rs-results-h" className="mb-3 text-[11px] font-semibold uppercase tracking-[0.14em] text-fg-mute">{t('rs_sec_results')}</h2>
            <ResultsList study={study} runs={runList} loading={!runs.data && !runs.error} error={runs.error} lang={lang}
              onOpen={setDrawer} onAnalyse={analyse} />
          </section>
          <section id="rs-analysis" aria-labelledby="rs-analysis-h" className="scroll-mt-4">
            <h2 id="rs-analysis-h" className="mb-3 text-[11px] font-semibold uppercase tracking-[0.14em] text-fg-mute">{t('rs_sec_analysis')}</h2>
            <Analysis key={study.id} study={study} runs={runList} source={source} setSource={setSource} />
          </section>
        </>}
      </main>
      {drawer && study && <RunDrawer key={drawer} id={drawer} study={study} onClose={() => setDrawer(null)} onAnalyse={analyse} onChanged={runs.refresh} />}
    </div>
  )
}
