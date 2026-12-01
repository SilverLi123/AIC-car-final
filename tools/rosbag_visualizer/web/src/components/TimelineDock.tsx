import { useEffect, useRef } from 'react'
import { Chart } from './Chart'
import { usePlayback } from '../lib/playback'
import { timeSeriesOption, COLORS } from '../lib/chartOptions'
import type { RunBundle } from '../types'
import { eventTone, fmtClock } from '../lib/utils'

export function TimelineDock({ bundle }: { bundle: RunBundle }) {
  const player = usePlayback()
  const canvas = useRef<HTMLCanvasElement>(null)
  const speed = bundle.series.odom_v?.points || []
  const cmd = bundle.series.cmd_v?.points || []
  const yaw = bundle.series.cmd_w?.points || []
  const events = bundle.events

  const speedOption = timeSeriesOption({
    series: [
      { name: '实际', color: COLORS.green, data: speed },
      { name: '指令', color: COLORS.amber, data: cmd, dashed: true },
    ],
    current: player.t,
    start: 0,
    end: bundle.duration,
    unit: 'm/s',
    zoom: false,
  })
  const yawOption = timeSeriesOption({
    series: [{ name: '指令角速度', color: COLORS.blue, data: yaw }],
    current: player.t,
    start: 0,
    end: bundle.duration,
    unit: 'rad/s',
    zoom: false,
  })

  useEffect(() => {
    const element = canvas.current
    if (!element) return
    const draw = () => {
      const dpr = window.devicePixelRatio || 1
      const rect = element.getBoundingClientRect()
      element.width = Math.max(1, Math.round(rect.width * dpr))
      element.height = Math.max(1, Math.round(rect.height * dpr))
      const ctx = element.getContext('2d')
      if (!ctx) return
      ctx.scale(dpr, dpr)
      const width = rect.width
      const height = rect.height
      ctx.clearRect(0, 0, width, height)
      ctx.fillStyle = '#0c0f13'
      ctx.fillRect(0, 0, width, height)
      const pad = 10
      const plotH = height - 14
      const duration = Math.max(0.01, bundle.duration)
      const x = (t: number) => pad + (t / duration) * (width - pad * 2)
      // loop range
      if (player.loop) {
        ctx.fillStyle = 'rgba(229,181,104,.08)'
        ctx.fillRect(x(player.loop.start), 2, x(player.loop.end) - x(player.loop.start), height - 4)
      }
      // speed curve
      if (speed.length > 1) {
        const values = speed.map((p) => p[1])
        const max = Math.max(0.2, ...values)
        ctx.beginPath()
        ctx.strokeStyle = 'rgba(127,199,155,.5)'
        ctx.lineWidth = 1
        speed.forEach((point, index) => {
          const px = x(point[0])
          const py = height - 6 - (point[1] / max) * plotH
          if (index === 0) ctx.moveTo(px, py)
          else ctx.lineTo(px, py)
        })
        ctx.stroke()
      }
      // events
      for (const event of events) {
        const px = x(event.t)
        const tone = eventTone(event.kind)
        const important = ['yellow_trigger', 'digit_turn', 'end_detected', 't_merge_done', 'reverse_brake', 'state'].includes(event.kind)
        if (!important) continue
        ctx.fillStyle = tone
        ctx.globalAlpha = event.kind === 'state' ? 0.45 : 0.95
        const h = event.kind === 'state' ? 5 : 9
        ctx.fillRect(Math.round(px), 2, event.kind === 'state' ? 1 : 2, h)
        ctx.globalAlpha = 1
      }
      // cursor
      const cx = x(player.t)
      ctx.strokeStyle = '#d7ff65'
      ctx.lineWidth = 1
      ctx.beginPath()
      ctx.moveTo(cx, 0)
      ctx.lineTo(cx, height)
      ctx.stroke()
      ctx.fillStyle = '#d7ff65'
      ctx.beginPath()
      ctx.arc(cx, 4, 2.5, 0, Math.PI * 2)
      ctx.fill()
    }
    draw()
    const observer = new ResizeObserver(draw)
    observer.observe(element)
    return () => observer.disconnect()
  }, [bundle.duration, events, player.loop, player.t, speed])

  const seekFromPointer = (event: React.PointerEvent<HTMLCanvasElement>) => {
    const rect = event.currentTarget.getBoundingClientRect()
    const ratio = Math.max(0, Math.min(1, (event.clientX - rect.left) / rect.width))
    player.seekEvent(ratio * bundle.duration)
  }

  let stateValue = ''
  for (const point of bundle.series.state?.points || []) if (point[0] <= player.t) stateValue = String(point[1])

  return (
    <div className="dock">
      <div className="dock-controls">
        <div className="transport">
          <button title="上一帧 (←)" onClick={() => player.stepFrame(-1)}>⏴</button>
          <button className="play" title="播放/暂停 (空格)" onClick={player.toggle}>{player.playing ? '❚❚' : '▶'}</button>
          <button title="下一帧 (→)" onClick={() => player.stepFrame(1)}>⏵</button>
        </div>
        <div className="time-readout">{fmtClock(player.t)} <span className="total">/ {fmtClock(bundle.duration)}</span></div>
        <select className="speed-select" value={player.speed} onChange={(event) => player.setSpeed(Number(event.target.value))}>
          {[0.25, 0.5, 1, 2, 4].map((value) => <option key={value} value={value}>{value}x</option>)}
        </select>
        <button className={`btn small ${player.loop ? 'primary' : ''}`}
                title="以当前时刻为起点循环 5 秒"
                onClick={() => player.setLoop(player.loop ? null : { start: player.t, end: Math.min(bundle.duration, player.t + 5) })}>
          {player.loop ? `循环 ${fmtClock(player.loop.start)}–${fmtClock(player.loop.end)}` : '局部循环'}
        </button>
        <div className="dock-spacer" />
        <div className="dock-statusline">
          <span>FRAME {player.frameIndex + 1}/{bundle.frames.length || 0}</span>
          <span>SKEW {player.frame?.skew_ms == null ? '—' : `${player.frame.skew_ms.toFixed(1)}ms`}</span>
          <span>EVENT {events.length}</span>
          <span>ANOMALY {bundle.anomalies.length}</span>
        </div>
      </div>
      <div className="dock-charts">
        <div className="mini-chart">
          <span className="mini-chart-label">线速度 m/s · 实际 / 指令</span>
          <Chart option={speedOption} className="chart" onEvents={{ click: (params: any) => { const value = params?.value?.[0] ?? params?.axisValue; if (typeof value === 'number') player.seekEvent(value) } }} />
        </div>
        <div className="mini-chart">
          <span className="mini-chart-label">角速度 rad/s · 最终指令</span>
          <Chart option={yawOption} className="chart" onEvents={{ click: (params: any) => { const value = params?.value?.[0] ?? params?.axisValue; if (typeof value === 'number') player.seekEvent(value) } }} />
        </div>
      </div>
      <div className="scrub-wrap">
        <canvas ref={canvas} className="scrub-canvas"
                onPointerDown={(event) => { event.currentTarget.setPointerCapture(event.pointerId); seekFromPointer(event) }}
                onPointerMove={(event) => { if (event.buttons === 1) seekFromPointer(event) }} />
      </div>
      <div className="dock-status">
        <span className="status-item"><span className="status-led" style={{ background: stateValue === 'lost' ? '#ff8f85' : stateValue === 'yellow_line_detected' ? '#d7ff65' : '#b8e986' }} />STATE {stateValue || '—'}</span>
        <span className="status-item">SRC {bundle.frame_source || '—'}</span>
        <span className="status-item">PARAMS {bundle.params_source === 'recorded' ? 'SNAPSHOT' : 'DEFAULT'}</span>
        <span className="status-item">DATA {bundle.source === 'synthetic' ? 'SYNTHETIC' : 'RECORDED'}</span>
        <span className="status-item" style={{ marginLeft: 'auto' }}>空格 播放/暂停 · ←/→ 逐帧 · Shift+←/→ 1s · Home/End</span>
      </div>
    </div>
  )
}
