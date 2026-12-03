// Shared helpers of the research page: method colours, status tones, run-type keys.
// 研究ページの共通関数：手法の色・状態の色・実行の種類
import { C } from '@/lib/colors'
import type { Tone } from '@/components/ui'
import type { Method, RunStatus, Study } from './types'

const PALETTE = [C.mute, C.s1, C.s2, C.s3, C.accent, C.s5, C.cyan, C.warn, C.s4, C.violet]

export function methodColor(m: Method | undefined, i: number): string {
  return m?.color || PALETTE[i % PALETTE.length]
}

/** id -> {method, colour, index} of a study / 手法の索引 */
export function methodIndex(study: Study) {
  const out: Record<string, { m: Method; color: string; i: number }> = {}
  study.methods.forEach((m, i) => { out[m.id] = { m, color: methodColor(m, i), i } })
  return out
}

export const STATUS_TONE: Record<RunStatus, Tone> = {
  queued: 'neutral', running: 'info', exporting: 'info', done: 'good', failed: 'bad', stopped: 'warn',
}
