import { useMemo, useState } from 'react'
import { api } from '../api'
import { Metric, Panel, SourceTag } from '../components/UI'
import { usePlayback } from '../lib/playback'
import type { RunBundle } from '../types'
import { eventTone, fmtMetric } from '../lib/utils'

const WIDTH = 900, HEIGHT = 520, PAD = 34

export function TrajectoryView({ bundle }: { bundle: RunBundle }) {
  const player = usePlayback()
  const points = bundle.trajectory.points
  const [segment, setSegment] = useState<any>(null)
  const [start, setStart] = useState('0')
  const [end, setEnd] = useState(String(Math.min(bundle.duration, 5).toFixed(1)))
  const [pending, setPending] = useState(false)

  const geometry = useMemo(() => {
    if (!points.length) return null
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity
    for (const point of points) {
      minX = Math.min(minX, point[1]); maxX = Math.max(maxX, point[1])
      minY = Math.min(minY, point[2]); maxY = Math.max(maxY, point[2])
    }
    const spanX = Math.max(1, maxX - minX), spanY = Math.max(1, maxY - minY)
    const scale = Math.min((WIDTH - PAD * 2) / spanX, (HEIGHT - PAD * 2) / spanY)
    const offsetX = (WIDTH - spanX * scale) / 2, offsetY = (HEIGHT - spanY * scale) / 2
    return {
      x: (value: number) => offsetX + (value - minX) * scale,
      y: (value: number) => HEIGHT - (offsetY + (value - minY) * scale),
      minX, maxX, minY, maxY,
    }
  }, [points])

  if (!geometry || !points.length) return <div className="view-pad"><div className="empty-state">该录包没有 Odom 轨迹数据。</div></div>
  let nearest = points[0]
  for (const point of points) if (point[0] <= player.t) nearest = point
  const path = points.map((point, index) => `${index ? 'L' : 'M'}${geometry.x(point[1]).toFixed(1)},${geometry.y(point[2]).toFixed(1)}`).join(' ')
  const traveled = points.filter((point) => point[0] <= player.t)
  const traveledPath = traveled.map((point, index) => `${index ? 'L' : 'M'}${geometry.x(point[1]).toFixed(1)},${geometry.y(point[2]).toFixed(1)}`).join(' ')
  const eventPoints = bundle.events.filter((event) => ['yellow_trigger', 'digit_turn', 'end_detected', 't_merge_done'].includes(event.kind))
  const segments = bundle.trajectory.curve_segments || []

  const seekOnMap = (event: React.MouseEvent<SVGSVGElement>) => {
    const rect = event.currentTarget.getBoundingClientRect()
    const cursorX = ((event.clientX - rect.left) / rect.width) * WIDTH
    const cursorY = ((event.clientY - rect.top) / rect.height) * HEIGHT
    let best = points[0], bestDistance = Infinity
    for (const point of points) {
      const dx = geometry.x(point[1]) - cursorX
      const dy = geometry.y(point[2]) - cursorY
      const distance = dx * dx + dy * dy
      if (distance < bestDistance) { bestDistance = distance; best = point }
    }
    player.seekEvent(best[0])
  }

  const analyze = async () => {
    setPending(true)
    try { setSegment(await api.segment(bundle.id, Number(start), Number(end))) } finally { setPending(false) }
  }

  return (
    <div className="view-scroll">
      <div className="view-pad stack">
        <div className="section-title-row">
          <h2>行驶轨迹</h2>
          <span className="desc">Odom XY 轨迹、关键事件位置、急弯 / 缓弯区间分析</span>
          <span style={{ marginLeft: 'auto' }}><SourceTag source="reconstructed" /></span>
        </div>
        <div className="metric-row">
          <Metric label="里程" value={fmtMetric(bundle.summary.distance_m, 2)} unit="m" />
          <Metric label="当前速度" value={fmtMetric(nearest[4], 2)} unit="m/s" />
          <Metric label="当前航向" value={fmtMetric(nearest[3] * 180 / Math.PI, 1)} unit="°" />
          <Metric label="急弯段" value={segments.filter((item) => item.kind === 'sharp').length} />
          <Metric label="缓弯段" value={segments.filter((item) => item.kind === 'gentle').length} />
        </div>
        <div className="split">
          <div className="traj-canvas-wrap" style={{ minHeight: 500 }}>
            <svg viewBox={`0 0 ${WIDTH} ${HEIGHT}`} className="traj-canvas" style={{ height: 500 }} onClick={seekOnMap}>
              <defs>
                <pattern id="grid" width="30" height="30" patternUnits="userSpaceOnUse">
                  <path d="M 30 0 L 0 0 0 30" fill="none" stroke="var(--line-soft)" strokeWidth="1" />
                </pattern>
              </defs>
              <rect width={WIDTH} height={HEIGHT} fill="url(#grid)" />
              <path d={path} fill="none" stroke="#b8b1a5" strokeWidth="1.8" strokeLinecap="round" strokeDasharray="4 5" />
              <path d={traveledPath} fill="none" stroke="#658575" strokeWidth="2.4" strokeLinecap="round" />
              {segments.map((item, index) => {
                const part = points.filter((point) => point[0] >= item.start && point[0] <= item.end)
                if (part.length < 2) return null
                const d = part.map((point, i) => `${i ? 'L' : 'M'}${geometry.x(point[1]).toFixed(1)},${geometry.y(point[2]).toFixed(1)}`).join(' ')
                return <path key={index} d={d} fill="none" stroke={item.kind === 'sharp' ? 'var(--red)' : 'var(--blue)'} strokeWidth="4" opacity="0.65" strokeLinecap="round" />
              })}
              {eventPoints.map((event, index) => {
                const point = points.reduce((best, current) => Math.abs(current[0] - event.t) < Math.abs(best[0] - event.t) ? current : best, points[0])
                return (
                  <g key={index}>
                    <circle cx={geometry.x(point[1])} cy={geometry.y(point[2])} r="5" fill={eventTone(event.kind)} stroke="var(--panel)" strokeWidth="1.5" />
                    <title>{`${event.label} · ${event.t.toFixed(2)}s`}</title>
                  </g>
                )
              })}
              <g transform={`translate(${geometry.x(nearest[1])},${geometry.y(nearest[2])}) rotate(${-nearest[3] * 180 / Math.PI})`}>
                <path d="M0,-9 L6,6 L0,3 L-6,6 Z" fill="var(--accent)" stroke="var(--panel)" strokeWidth="0.8" />
              </g>
            </svg>
            <div className="traj-hud">ODO XY · t={player.t.toFixed(2)}s · x={nearest[1].toFixed(2)} y={nearest[2].toFixed(2)} · 点击轨迹跳转</div>
            <div className="traj-legend"><span style={{ color: 'var(--red)' }}>— 急弯</span><span style={{ color: 'var(--blue)' }}>— 缓弯</span><span style={{ color: 'var(--accent)' }}>● 当前</span></div>
          </div>
          <div className="stack">
            <Panel title="任意时间区间分析" subtitle="净航向 / 累计转向 / 曲率">
              <div className="panel-body">
                <div style={{ display: 'flex', gap: 6, alignItems: 'center', marginBottom: 8 }}>
                  <input className="axis-input" value={start} onChange={(event) => setStart(event.target.value)} />
                  <span style={{ color: 'var(--dim)' }}>→</span>
                  <input className="axis-input" value={end} onChange={(event) => setEnd(event.target.value)} />
                  <button className="btn small" onClick={analyze} disabled={pending}>{pending ? '计算…' : '计算'}</button>
                  <button className="btn small" onClick={() => { setStart(player.t.toFixed(2)); setEnd(Math.min(bundle.duration, player.t + 5).toFixed(2)) }}>取当前5s</button>
                </div>
                {segment && segment.available ? (
                  <div className="kv">
                    <span className="k">净航向变化</span><span className="v">{fmtMetric(segment.net_heading_deg, 1)}°</span>
                    <span className="k">累计绝对转向</span><span className="v">{fmtMetric(segment.absolute_turn_deg, 1)}°</span>
                    <span className="k">行驶距离</span><span className="v">{fmtMetric(segment.distance_m, 2)} m</span>
                    <span className="k">平均曲率</span><span className="v">{fmtMetric(segment.mean_curvature, 3)} rad/m</span>
                    <span className="k">峰值曲率</span><span className="v">{fmtMetric(segment.peak_curvature, 3)} rad/m</span>
                    <span className="k">持续时间</span><span className="v">{fmtMetric(segment.duration, 2)} s</span>
                    <span className="k">平均 / 峰值速度</span><span className="v">{fmtMetric(segment.mean_speed, 2)} / {fmtMetric(segment.peak_speed, 2)}</span>
                  </div>
                ) : <div style={{ color: 'var(--dim)', fontSize: 10.5 }}>输入时间区间后计算。分析仅作为后续 Fork 支路分类与地图记忆实验依据。</div>}
              </div>
            </Panel>
            <Panel title="弯道分割" subtitle="由 Odom 航向变化重构" actions={<span className="tag">{segments.length}</span>}>
              <div className="panel-body" style={{ padding: 0, maxHeight: 330, overflow: 'auto' }}>
                <table className="table">
                  <thead><tr><th>#</th><th>区间</th><th>类型</th><th>净航向</th><th>峰值κ</th></tr></thead>
                  <tbody>
                    {segments.map((item, index) => (
                      <tr key={index} className="clickable" onClick={() => { setStart(item.start.toFixed(2)); setEnd(item.end.toFixed(2)); player.seekEvent(item.start) }}>
                        <td className="mono">{index + 1}</td>
                        <td className="mono">{item.start.toFixed(1)}–{item.end.toFixed(1)}s</td>
                        <td><span className={`tag ${item.kind === 'sharp' ? 'inferred' : ''}`}>{item.kind === 'sharp' ? '急弯' : '缓弯'}</span></td>
                        <td className="mono">{item.net_heading_deg.toFixed(0)}°</td>
                        <td className="mono">{item.peak_curvature.toFixed(2)}</td>
                      </tr>
                    ))}
                  </tbody>
                </table>
              </div>
            </Panel>
          </div>
        </div>
        <Panel title="分析口径">
          <div className="panel-body"><ul className="limitation-list">
            <li>轨迹由录制 Odom 位姿重建；里程为相邻位姿欧氏距离累加。</li>
            <li>曲率 κ = ω / max(0.08, |v|)，弯道分割阈值 κ≥0.18 rad/m 且持续 ≥0.45s；仅用于离线分析，不接入车辆控制。</li>
            <li>急弯判定：峰值曲率 ≥0.60 rad/m 或净航向 ≥55°。</li>
          </ul></div>
        </Panel>
      </div>
    </div>
  )
}
