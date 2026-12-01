import type { EventItem } from '../types'

export function fmtTime(value: number | null | undefined, digits = 2): string {
  if (value === null || value === undefined || Number.isNaN(value)) return '—'
  return value.toFixed(digits)
}

export function fmtClock(value: number | null | undefined): string {
  if (value === null || value === undefined || Number.isNaN(value)) return '—'
  const sign = value < 0 ? '-' : ''
  const abs = Math.abs(value)
  const minutes = Math.floor(abs / 60)
  const seconds = abs - minutes * 60
  return `${sign}${String(minutes).padStart(2, '0')}:${seconds.toFixed(2).padStart(5, '0')}`
}

export function fmtMetric(value: any, digits = 2, suffix = ''): string {
  if (value === null || value === undefined || value === '' || Number.isNaN(Number(value))) return '—'
  return `${Number(value).toFixed(digits)}${suffix}`
}

export function binarySearchFrame(times: number[], target: number): number {
  if (!times.length) return 0
  let lo = 0
  let hi = times.length - 1
  if (target <= times[0]) return 0
  if (target >= times[hi]) return hi
  while (lo < hi) {
    const mid = Math.ceil((lo + hi) / 2)
    if (times[mid] <= target) lo = mid
    else hi = mid - 1
  }
  return lo
}

export function nearestPoint(points: [number, number][], target: number): number {
  if (!points.length) return 0
  return binarySearchFrame(points.map((p) => p[0]), target)
}

export function eventTone(kind: string): string {
  if (kind === 'yellow_trigger' || kind === 'yellow_stop_start') return '#d7ff65'
  if (kind === 'end_detected' || kind === 'lap_reset') return '#b8e986'
  if (kind === 'digit_turn' || kind === 'digit_skip' || kind === 'digit_rollover') return '#79dfff'
  if (kind === 'reverse_brake' || kind === 'reverse_brake_end') return '#fbd151'
  if (kind === 't_merge_arm' || kind === 't_merge_wall' || kind === 't_merge_done') return '#a58cff'
  if (kind === 'state' && kind !== 'state') return '#8d99ae'
  if (kind === 'mux') return '#8d99ae'
  return '#8d99ae'
}

export function severityTone(severity: string): string {
  if (severity === 'critical') return '#ff8f85'
  if (severity === 'warning') return '#d7ff65'
  return '#8f919c'
}

export function sourceLabel(source: string): string {
  if (source === 'recorded') return '实车记录'
  if (source === 'reconstructed') return '离线重建'
  if (source === 'inferred') return '分析推断'
  if (source === 'default') return '默认参数'
  if (source === 'unavailable') return '不可用'
  if (source === 'synthetic') return '合成示例'
  return source || '—'
}

export function downloadText(filename: string, text: string, type = 'text/csv') {
  const blob = new Blob([text], { type })
  const url = URL.createObjectURL(blob)
  const anchor = document.createElement('a')
  anchor.href = url
  anchor.download = filename
  anchor.click()
  URL.revokeObjectURL(url)
}

export function groupEvents(events: EventItem[]): Record<string, EventItem[]> {
  const groups: Record<string, EventItem[]> = {}
  for (const event of events) {
    const key = event.kind.split('_')[0]
    groups[key] = groups[key] || []
    groups[key].push(event)
  }
  return groups
}


export function importantEvents(events: EventItem[]): EventItem[] {
  const kinds = new Set(['yellow_trigger', 'digit_turn', 'end_detected', 't_merge_done', 'reverse_brake', 'intersection'])
  return events.filter((event) => kinds.has(event.kind))
}
