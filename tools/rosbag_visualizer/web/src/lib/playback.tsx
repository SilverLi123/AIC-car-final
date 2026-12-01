import { createContext, useCallback, useContext, useEffect, useMemo, useRef, useState } from 'react'
import type { FrameRef } from '../types'
import { binarySearchFrame } from './utils'

interface LoopRange { start: number; end: number }

interface PlaybackValue {
  t: number
  playing: boolean
  speed: number
  loop: LoopRange | null
  frameIndex: number
  frame: FrameRef | null
  setTime: (value: number) => void
  seekEvent: (value: number) => void
  toggle: () => void
  play: () => void
  pause: () => void
  setSpeed: (value: number) => void
  setLoop: (value: LoopRange | null) => void
  stepFrame: (direction: number) => void
}

const PlaybackContext = createContext<PlaybackValue | null>(null)

export function PlaybackProvider({ duration, frames, active = true, children }: {
  duration: number
  frames: FrameRef[]
  active?: boolean
  children: React.ReactNode
}) {
  const frameTimes = useMemo(() => frames.map((frame) => frame.t), [frames])
  const [t, setT] = useState(0)
  const [playing, setPlaying] = useState(false)
  const [speed, setSpeed] = useState(1)
  const [loop, setLoop] = useState<LoopRange | null>(null)
  const state = useRef({ t: 0, playing: false, speed: 1, loop: null as LoopRange | null, last: 0 })
  state.current.playing = playing
  state.current.speed = speed
  state.current.loop = loop

  const clamp = useCallback((value: number) => Math.max(0, Math.min(duration || 0, value)), [duration])
  const setTime = useCallback((value: number) => {
    const next = clamp(value)
    state.current.t = next
    setT(next)
  }, [clamp])

  useEffect(() => {
    if (!active) setPlaying(false)
  }, [active])

  useEffect(() => {
    if (!playing) return
    let raf = 0
    let last = performance.now()
    let lastRender = 0
    const tick = (now: number) => {
      const delta = Math.min(0.12, (now - last) / 1000)
      last = now
      let next = state.current.t + delta * state.current.speed
      const range = state.current.loop
      if (range) {
        if (next >= range.end) next = range.start + ((next - range.start) % Math.max(0.05, range.end - range.start))
      } else if (next >= duration) {
        next = duration
        state.current.playing = false
        setPlaying(false)
      }
      state.current.t = next
      if (now - lastRender > 28 || !state.current.playing) {
        lastRender = now
        setT(next)
      }
      if (state.current.playing) raf = requestAnimationFrame(tick)
    }
    raf = requestAnimationFrame(tick)
    return () => cancelAnimationFrame(raf)
  }, [playing, duration])

  const toggle = useCallback(() => {
    if (state.current.t >= duration && !state.current.loop) state.current.t = 0
    setPlaying((value) => !value)
  }, [duration])
  const play = useCallback(() => setPlaying(true), [])
  const pause = useCallback(() => setPlaying(false), [])
  const seekEvent = useCallback((value: number) => {
    setTime(value)
    setPlaying(false)
  }, [setTime])

  const frameIndex = binarySearchFrame(frameTimes, t)
  const frame = frames.length ? frames[frameIndex] : null

  const stepFrame = useCallback((direction: number) => {
    if (!frameTimes.length) return
    const current = binarySearchFrame(frameTimes, state.current.t)
    const next = Math.max(0, Math.min(frameTimes.length - 1, current + direction))
    seekEvent(frameTimes[next])
  }, [frameTimes, seekEvent])

  useEffect(() => {
    if (!active) return
    const handler = (event: KeyboardEvent) => {
      const target = event.target as HTMLElement
      if (event.defaultPrevented || target?.closest('input, textarea, select, [contenteditable], dialog')) return
      if (event.code === 'Space' && !target?.closest('button, a, summary')) {
        event.preventDefault()
        toggle()
      } else if (event.key === 'ArrowLeft') {
        event.preventDefault()
        if (event.shiftKey) setTime(state.current.t - 1)
        else stepFrame(-1)
      } else if (event.key === 'ArrowRight') {
        event.preventDefault()
        if (event.shiftKey) setTime(state.current.t + 1)
        else stepFrame(1)
      } else if (event.key === 'Home') {
        setTime(0)
      } else if (event.key === 'End') {
        setTime(duration)
      }
    }
    window.addEventListener('keydown', handler)
    return () => window.removeEventListener('keydown', handler)
  }, [active, toggle, setTime, stepFrame, duration])

  return (
    <PlaybackContext.Provider value={{
      t, playing, speed, loop, frameIndex, frame,
      setTime, seekEvent, toggle, play, pause, setSpeed, setLoop, stepFrame,
    }}>
      {children}
    </PlaybackContext.Provider>
  )
}

export function usePlayback() {
  const value = useContext(PlaybackContext)
  if (!value) throw new Error('usePlayback outside provider')
  return value
}
