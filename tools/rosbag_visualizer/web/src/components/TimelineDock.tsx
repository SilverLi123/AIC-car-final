import { useId, useMemo, useState } from 'react'
import type { CSSProperties } from 'react'
import { usePlayback } from '../lib/playback'
import { fmtClock } from '../lib/utils'
import type { ReviewEvent } from '../lib/reviewEvents'
import type { RunBundle } from '../types'
import { Icon } from './Icon'

const SPEEDS = [0.25, 0.5, 1, 2, 4]

function axisTicks(duration: number) {
  if (duration <= 0) return [0]
  const target = duration / 4
  const base = Math.max(0.1, 10 ** Math.floor(Math.log10(target)))
  const step = ([1, 2, 2.5, 5, 10].find((factor) => factor * base >= target) ?? 10) * base
  const ticks = [0]
  for (let tick = step; tick <= duration - step * 0.65; tick += step) ticks.push(tick)
  return [...ticks, duration]
}

function SpeedTrace({ duration, points }: { duration: number; points: [number, number][] }) {
  const trace = useMemo(() => {
    let min = 0, max = 0.1
    for (const [, value] of points) {
      min = Math.min(min, value)
      max = Math.max(max, value)
    }
    const path = points.map(([t, v]) =>
      `${(t / duration * 1000).toFixed(2)},${(48 - (v - min) / (max - min) * 44).toFixed(2)}`,
    ).join(' ')
    return { path, max: max.toFixed(2), min: min.toFixed(2) }
  }, [duration, points])
  return (
    <div className="speed-trace">
      <div><span>实测速度</span><span>{trace.min} 至 {trace.max} m/s</span></div>
      <svg viewBox="0 0 1000 50" preserveAspectRatio="none" role="img" aria-label="全程实测速度曲线">
        <polyline points={trace.path} fill="none" stroke="currentColor" strokeWidth="1.5" vectorEffect="non-scaling-stroke" />
      </svg>
    </div>
  )
}

export function TimelineDock({ bundle, markers, selectedId, onEvent }: {
  bundle: RunBundle
  markers: ReviewEvent[]
  selectedId: string | null
  onEvent: (event: ReviewEvent) => void
}) {
  const player = usePlayback()
  const [curveOpen, setCurveOpen] = useState(false)
  const titleId = useId()
  const scrubId = useId()
  const duration = bundle.duration
  const speed = bundle.series.odom_v?.points
  const ratio = (t: number) => duration > 0 ? Math.min(100, Math.max(0, t / duration * 100)) : 0
  const loop = player.loop
  const canPlay = duration > 0
  const ticks = useMemo(() => axisTicks(duration), [duration])

  return (
    <section className="timeline" aria-labelledby={titleId}>
      <div className="timeline-header">
        <h2 id={titleId}>时间轴</h2>
        {canPlay && !!speed?.length && (
          <button type="button" className="quiet-button" aria-expanded={curveOpen} onClick={() => setCurveOpen(!curveOpen)}>
            <Icon name="curve" />速度曲线<Icon name="chevron" size={13} />
          </button>
        )}
      </div>
      {curveOpen && canPlay && !!speed?.length && <SpeedTrace duration={duration} points={speed} />}
      <div className="timeline-scrub">
        <div className="timeline-scale" style={{ '--position': `${ratio(player.t)}%` } as CSSProperties}>
          <div className="timeline-track" aria-hidden="true">
            <div className="timeline-progress" />
            {loop && <div className="timeline-loop" style={{ left: `${ratio(loop.start)}%`, width: `${ratio(loop.end) - ratio(loop.start)}%` }} />}
            <div className="timeline-playhead" />
          </div>
          <label className="sr-only" htmlFor={scrubId}>回放时刻</label>
          <input id={scrubId} className="timeline-range" type="range" min={0} max={duration || 1} step="any"
                 disabled={!canPlay} value={player.t} aria-valuetext={fmtClock(player.t)}
                 onChange={(event) => player.seekEvent(event.currentTarget.valueAsNumber)} />
          <div className="timeline-markers">
            {markers.map((event) => (
              <button key={event.id} type="button" className="timeline-marker" data-tone={event.tone}
                      style={{ left: `${ratio(event.time)}%` }} aria-pressed={selectedId === event.id}
                      title={`${event.title} · ${fmtClock(event.time)}`}
                      aria-label={`定位到${event.title}，${fmtClock(event.time)}`}
                      onClick={() => onEvent(event)} />
            ))}
          </div>
        </div>
        <div className="timeline-axis" aria-hidden="true">
          {ticks.map((tick) => (
            <span key={tick} style={{ left: `${ratio(tick)}%` }}>{fmtClock(tick).replace(/\.00$/, '')}</span>
          ))}
        </div>
      </div>
      <div className="timeline-controls">
        <div className="transport">
          <button type="button" className="transport-step" aria-label="上一帧" title="上一帧（←）"
                  disabled={!bundle.frames.length || player.frameIndex === 0} onClick={() => player.stepFrame(-1)}>
            <Icon name="previous" />
          </button>
          <button type="button" className="transport-play" aria-label={player.playing ? '暂停' : '播放'}
                  title="播放或暂停（空格）" disabled={!canPlay} onClick={player.toggle}>
            <Icon name={player.playing ? 'pause' : 'play'} size={21} />
          </button>
          <button type="button" className="transport-step" aria-label="下一帧" title="下一帧（→）"
                  disabled={!bundle.frames.length || player.frameIndex === bundle.frames.length - 1} onClick={() => player.stepFrame(1)}>
            <Icon name="next" />
          </button>
        </div>
        <div className="time-readout">{fmtClock(player.t)} <span>/ {fmtClock(duration)}</span></div>
        <div className="timeline-options">
          <label className="speed-select-wrap">
            <span className="sr-only">播放倍速</span>
            <select value={player.speed} disabled={!canPlay} onChange={(event) => player.setSpeed(Number(event.target.value))}>
              {SPEEDS.map((value) => <option key={value} value={value}>{value}×</option>)}
            </select>
            <Icon name="chevron" size={13} />
          </label>
          <button type="button" className="quiet-button timeline-loop-button" aria-pressed={!!loop}
                  disabled={!loop && player.t >= duration} title="从当前时刻起循环播放 5 秒"
                  aria-label={loop ? '关闭局部循环' : '局部循环'}
                  onClick={() => player.setLoop(loop ? null : { start: player.t, end: Math.min(duration, player.t + 5) })}>
            <Icon name="loop" /><span>{loop ? '循环中' : '局部循环'}</span>
          </button>
        </div>
      </div>
    </section>
  )
}
