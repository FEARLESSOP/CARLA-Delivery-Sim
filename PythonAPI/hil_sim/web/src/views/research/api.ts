// Every research-runs request goes through here. With ?mock=1 in the page URL the answers come
// from mock.ts instead of the server (development before the backend routes are live).
// 研究実行の全リクエスト。?mock=1 ならサーバではなく mock.ts の模擬データを返す（開発用）。
import { useEffect, useRef, useState } from 'react'
import { getJSON, postJSON } from '@/lib/api'
import { normRun, normStudy, type Resources, type RunDetail, type RunEntry, type Study } from './types'

export const MOCK = typeof window !== 'undefined' && new URLSearchParams(window.location.search).get('mock') === '1'

type MockMod = typeof import('./mock')
let mockMod: Promise<MockMod> | null = null
const mock = () => (mockMod ??= import('./mock'))

export const api = {
  async studies(): Promise<Study[]> {
    const raw = MOCK ? (await mock()).mockStudies() : await getJSON<unknown>('/rl/studies')
    const list = Array.isArray(raw) ? raw : (raw as { studies?: unknown[] })?.studies ?? []
    return (list as (Partial<Study> & { id: string })[]).filter((s) => s && s.id).map(normStudy)
  },
  async runs(study: string): Promise<RunEntry[]> {
    const raw = MOCK ? (await mock()).mockRuns(study) : await getJSON<unknown>(`/rl/runs?study=${encodeURIComponent(study)}`)
    const list = Array.isArray(raw) ? raw : (raw as { runs?: unknown[] })?.runs ?? []
    return (list as (Partial<RunEntry> & { id: string })[]).filter((r) => r && r.id).map(normRun)
  },
  async run(id: string): Promise<RunDetail> {
    const raw = MOCK ? (await mock()).mockRun(id) : await getJSON<RunDetail>(`/rl/runs/${encodeURIComponent(id)}`)
    return { ...raw, ...normRun(raw) }
  },
  async start(body: { study: string; world: string; type: string; methods: string[]; params: Record<string, unknown>; name?: string }): Promise<{ id: string; dir?: string }> {
    if (MOCK) return (await mock()).mockStart(body)
    return postJSON<{ id: string; dir?: string }>('/rl/runs', body)
  },
  async stop(id: string): Promise<void> {
    if (MOCK) return (await mock()).mockStop(id)
    await postJSON(`/rl/runs/${encodeURIComponent(id)}/stop`, {})
  },
  /** requested route: free memory and disk / 要求ルート：空きメモリとディスク */
  async resources(): Promise<Resources | null> {
    if (MOCK) return (await mock()).mockResources()
    try { return await getJSON<Resources>('/rl/research/resources') } catch { return null }
  },
  async training(url: string): Promise<Record<string, Record<string, number | null>[]> | null> {
    if (MOCK) return (await mock()).mockTraining()
    try {
      const d = await getJSON<{ training?: Record<string, Record<string, number | null>[]> }>(url)
      return d.training ?? null
    } catch { return null }
  },
}

export const fileUrl = (id: string, path: string, dl = false) =>
  MOCK ? '' : `/rl/runs/${encodeURIComponent(id)}/file/${path.split('/').map(encodeURIComponent).join('/')}${dl ? '?dl=1' : ''}`
export const zipUrl = (id: string) => (MOCK ? '' : `/rl/runs/${encodeURIComponent(id)}/zip`)

/** Load ``fn`` on mount / key change, then every ``ms`` (0 = once) while the tab is visible.
 *  Requests never overlap. / 表示中だけ一定間隔で読み込む（重複なし） */
export function useLoad<T>(key: string | null, fn: () => Promise<T>, ms = 0) {
  const [data, setData] = useState<T | null>(null)
  const [error, setError] = useState<string | null>(null)
  const fnRef = useRef(fn)
  fnRef.current = fn
  const tick = useRef<() => void>(() => {})
  const [dataKey, setDataKey] = useState(key)
  if (dataKey !== key) { setDataKey(key); setData(null); setError(null) }
  useEffect(() => {
    if (key == null) return
    let alive = true, busy = false, first = true
    const run = async () => {
      if (busy || (document.hidden && !first)) return
      first = false; busy = true
      try { const d = await fnRef.current(); if (alive) { setData(d); setError(null) } }
      catch (e) { if (alive) setError(e instanceof Error ? e.message : String(e)) }
      finally { busy = false }
    }
    tick.current = run
    run()
    const id = ms > 0 ? window.setInterval(run, ms) : 0
    const onVis = () => { if (!document.hidden && ms > 0) run() }
    document.addEventListener('visibilitychange', onVis)
    return () => { alive = false; if (id) window.clearInterval(id); document.removeEventListener('visibilitychange', onVis) }
  }, [key, ms])
  return { data, error, refresh: () => tick.current() }
}
