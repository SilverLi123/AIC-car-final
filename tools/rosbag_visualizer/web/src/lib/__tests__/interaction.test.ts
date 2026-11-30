import { describe, expect, it } from 'vitest'
import { binarySearchFrame, fmtClock, nearestPoint } from '../utils'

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
    expect(nearestPoint([[0, 0], [1, 1], [2, 4]], 1.4)).toBe(1)
  })
})
