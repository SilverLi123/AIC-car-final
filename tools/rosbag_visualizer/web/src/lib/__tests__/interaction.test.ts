import { describe, expect, it } from 'vitest'
import { binarySearchFrame, fmtClock, latestPoint, nearestPoint } from '../utils'
import { buildReviewEvents } from '../reviewEvents'
import type { Anomaly, EventItem } from '../../types'

describe('playback frame lookup', () => {
  const frames = [0, 0.1, 0.2, 0.5, 1.0]
  it('finds latest frame at or before t', () => {
    expect(binarySearchFrame(frames, -1)).toBe(0)
    expect(binarySearchFrame(frames, 0.19)).toBe(1)
    expect(binarySearchFrame(frames, 0.2)).toBe(2)
    expect(binarySearchFrame(frames, 0.9)).toBe(3)
    expect(binarySearchFrame(frames, 2)).toBe(4)
  })
  it('formats timeline and nearest points', () => {
    expect(fmtClock(65.234)).toBe('01:05.23')
    expect(fmtClock(59.997)).toBe('01:00.00')
    expect(nearestPoint([[0, 0], [1, 1], [2, 4]], 1.4)).toBe(1)
  })
})

function event(kind: string, t: number, value?: string): EventItem {
  return { kind, label: kind, t, t_end: t, value, detail: '', source: 'recorded', confidence: 'confirmed', metrics: {} }
}

describe('review events', () => {
  it('keeps a recorded yellow stop without a matching trigger and suppresses duplicate signals', () => {
    const { ordered } = buildReviewEvents({
      anomalies: [],
      events: [
        event('state', 0, 'lost'),
        event('start', 1),
        event('state', 3, 'yellow_line_detected'),
        event('yellow_stop_start', 3),
        event('yellow_trigger', 3.02),
        event('state', 6, 'yellow_line_detected'),
      ],
    })
    expect(ordered.map(({ title, time }) => [title, time])).toEqual([
      ['车辆启动', 1],
      ['识别到黄线', 3.02],
      ['黄线停车', 6],
    ])
  })

  it('keeps a late critical anomaly visible and preserves its recorded seek position', () => {
    const anomaly = (id: number, severity: Anomaly['severity']): Anomaly => ({
      id: String(id), rule: 'end_miss', title: '终点', severity, evidence_class: 'inferred',
      t_start: id, t_end: id + 1, jump_t: id + 0.2, duration: 1,
      description: '', evidence: {}, sources: [], recommendation: '',
    })
    const { ordered, featured } = buildReviewEvents({
      anomalies: [anomaly(1, 'warning'), anomaly(2, 'warning'), anomaly(3, 'warning'), anomaly(4, 'warning'), anomaly(5, 'critical')],
      events: [],
    })
    expect(ordered).toHaveLength(5)
    expect(featured.map(({ time }) => time)).toEqual([1.2, 2.2, 3.2, 5.2])
  })

  it('does not use a future sample for the current vehicle state', () => {
    const points: [number, string][] = [[1, 'tracking'], [3, 'lost']]
    expect(latestPoint(points, 0.5)).toBeUndefined()
    expect(latestPoint(points, 2.5)).toEqual([1, 'tracking'])
    expect(latestPoint(points, 3)).toEqual([3, 'lost'])
  })
})
