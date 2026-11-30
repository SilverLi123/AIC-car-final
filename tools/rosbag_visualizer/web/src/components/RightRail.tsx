import { useMemo } from 'react'
import { usePlayback } from '../lib/playback'
import type { EventItem, RunBundle } from '../types'
import { fmtMetric, eventTone } from '../lib/utils'

function latest(points: [number, number][] | undefined, t: number): { value: number | null; age: number | null } {
  if (!points || !points.length) return { value: null, age: null }
  let lo = 0, hi = points.length - 1
  if (t < points[0][0]) return { value: null, age: null }
  while (lo < hi) {
    const mid = Math.ceil((lo + hi) / 2)
    if (points[mid][0] <= t) lo = mid
    else hi = mid - 1
  }
  return { value: points[lo][1], age: t - points[lo][0] }
}

function fmtAge(age: number | null): string {
  if (age === null) return '—'
  if (age < 0.001) return '0ms'
  return `${Math.round(age * 1000)}ms`
}

function TrajectoryMini({ bundle }: { bundle: RunBundle }) {
  const player = usePlayback()
  const points = bundle.trajectory.points
  const events = bundle.events.filter((event) => ['yellow_trigger', 'digit_turn', 'end_detected', 't_merge_done'].includes(event.kind))
  const geometry = useMemo(() => {
    if (!points.length) return null
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity
    for (const point of points) {
      minX = Math.min(minX, point[1]); maxX = Math.max(maxX, point[1])
      minY = Math.min(minY, point[2]); maxY = Math.max(maxY, point[2])
    }
    const padX = Math.max(0.4, (maxX - minX) * 0.1)
    const padY = Math.max(0.4, (maxY - minY) * 0.1)
    return { minX: minX - padX, maxX: maxX + padX, minY: minY - padY, maxY: maxY + padY }
  }, [points])
  if (!geometry) return <div className="empty-state" style={{ padding: 14 }}>无 Odom 轨迹</div>
  const width = 280, height = 170
  const sx = (x: number) => ((x - geometry.minX) / (geometry.maxX - geometry.minX)) * (width - 20) + 10
  const sy = (y: number) => height - (((y - geometry.minY) / (geometry.maxY - geometry.minY)) * (height - 20) + 10)
  const path = points.map((point, index) => `${index ? 'L' : 'M'}${sx(point[1]).toFixed(1)},${sy(point[2]).toFixed(1)}`).join(' ')
  const traveled = points.filter((point) => point[0] <= player.t)
  const traveledPath = traveled.map((point, index) => `${index ? 'L' : 'M'}${sx(point[1]).toFixed(1)},${sy(point[2]).toFixed(1)}`).join(' ')
  let nearest = points[0]
  for (const point of points) if (point[0] <= player.t) nearest = point
  const nearestEventTime = (event: EventItem) => event.t
  return (
    <svg viewBox={`0 0 ${width} ${height}`} style={{ width: '100%', height: 170, display: 'block' }}>
      <rect x="0" y="0" width={width} height={height} fill="#0a0c10" />
      <path d={path} fill="none" stroke="#2b323c" strokeWidth="1.2" strokeLinecap="round" />
      <path d={traveledPath} fill="none" stroke="#8794a6" strokeWidth="1.8" strokeLinecap="round" />
      {events.map((event, index) => {
        const point = points.reduce((best, current) => Math.abs(current[0] - nearestEventTime(event)) < Math.abs(best[0] - nearestEventTime(event)) ? current : best, points[0])
        return <circle key={index} cx={sx(point[1])} cy={sy(point[2])} r="2.8" fill={eventTone(event.kind)} opacity="0.9" />
      })}
      <circle cx={sx(nearest[1])} cy={sy(nearest[2])} r="5" fill="#e5b568" stroke="#171208" strokeWidth="1.5" />
      <line x1={sx(nearest[1])} y1={sy(nearest[2])} x2={sx(nearest[1]) + Math.cos(-nearest[3]) * 13} y2={sy(nearest[2]) + Math.sin(-nearest[3]) * 13} stroke="#e5b568" strokeWidth="1.5" />
      <text x="8" y="13" fill="#5c6574" fontSize="8" fontFamily="ui-monospace, monospace">XY / ODOM</text>
      <text x={width - 8} y={height - 7} textAnchor="end" fill="#5c6574" fontSize="8" fontFamily="ui-monospace, monospace">{fmtMetric(nearest[5], 2)} m</text>
    </svg>
  )
}

export function RightRail({ bundle }: { bundle: RunBundle }) {
  const player = usePlayback()
  const series = bundle.series
  const odomV = latest(series.odom_v?.points, player.t)
  const odomW = latest(series.odom_w?.points, player.t)
  const cmdV = latest(series.cmd_v?.points, player.t)
  const cmdW = latest(series.cmd_w?.points, player.t)
  const centroidX = latest(series.centroid_x?.points, player.t)
  const centroidY = latest(series.centroid_y?.points, player.t)
  const statePoints = series.state?.points || []
  let stateValue = '—'
  for (const point of statePoints) if (point[0] <= player.t) stateValue = String(point[1])
  const stateClass = stateValue === 'tracking' ? 'tracking' : stateValue === 'lost' ? 'lost' : 'yellow'
  const stateLabel = stateValue === 'tracking' ? 'TRACKING' : stateValue === 'lost' ? 'LOST' : stateValue === 'yellow_line_detected' ? 'YELLOW STOP' : '—'

  let latestDecision: EventItem | null = null
  for (const event of bundle.events) {
    if (event.t <= player.t && ['digit_turn', 'digit_skip', 'end_detected', 't_merge_done', 'yellow_trigger'].includes(event.kind)) latestDecision = event
  }

  return (
    <aside className="rightrail">
      <div className="rail-section">
        <div className="rail-title"><span>当前帧决策</span><span className={`state-pill ${stateClass}`}>{stateLabel}</span></div>
        <div className="kv">
          <span className="k">实际速度</span><span className="v">{fmtMetric(odomV.value, 2)} m/s <span style={{ color: '#5c6574' }}>· {fmtAge(odomV.age)}</span></span>
          <span className="k">实际角速度</span><span className="v">{fmtMetric(odomW.value, 2)} rad/s</span>
          <span className="k">最终指令</span><span className="v">{fmtMetric(cmdV.value, 2)} m/s / {fmtMetric(cmdW.value, 2)}</span>
          <span className="k">巡线质心</span><span className="v">{fmtMetric(centroidX.value, 3)}, {fmtMetric(centroidY.value, 2)} <span style={{ color: '#5c6574' }}>· {fmtAge(centroidX.age)}</span></span>
          <span className="k">图像同步</span><span className={`v ${Math.abs(player.frame?.skew_ms || 0) > 100 ? 'warn' : ''}`}>{player.frame?.skew_ms == null ? '—' : `${player.frame.skew_ms.toFixed(1)} ms`}</span>
          <span className="k">记录 / Header</span><span className="v" style={{ fontSize: 9.5 }}>{player.frame ? `${player.frame.record_t.toFixed(2)} / ${player.frame.header_t == null ? '—' : player.frame.header_t.toFixed(2)} s` : '—'}</span>
        </div>
        {latestDecision && (
          <div style={{ marginTop: 9, paddingTop: 8, borderTop: '1px solid var(--line-soft)' }}>
            <div style={{ fontSize: 9, color: '#5c6574', letterSpacing: '.1em', marginBottom: 4 }}>最近决策事件</div>
            <div style={{ display: 'flex', gap: 7, alignItems: 'center' }}>
              <span className="dot" style={{ background: eventTone(latestDecision.kind) }} />
              <span style={{ fontSize: 11 }}>{latestDecision.label}</span>
              <span className="mono" style={{ marginLeft: 'auto', fontSize: 9.5, color: '#5c6574' }}>{latestDecision.t.toFixed(2)}s</span>
            </div>
            <div style={{ color: '#8c96a7', fontSize: 10, marginTop: 4, lineHeight: 1.45 }}>
              {latestDecision.kind === 'digit_turn' && `conf ${latestDecision.metrics.confidence} · share ${latestDecision.metrics.share} · x_diff ${latestDecision.metrics.x_diff}`}
              {latestDecision.kind === 'digit_skip' && `拒绝原因：${latestDecision.metrics.reject_reason}`}
              {latestDecision.kind === 'end_detected' && `blk ${latestDecision.metrics.black_bar_coverage} · END_B ${latestDecision.metrics.end_blue_ratio} · blobs ${latestDecision.metrics.end_white_blobs}`}
              {latestDecision.kind === 'yellow_trigger' && `黄线计数 ${latestDecision.metrics.count}${latestDecision.metrics.total ? '/' + latestDecision.metrics.total : ''}`}
              {latestDecision.kind === 't_merge_done' && `用时 ${latestDecision.metrics.duration}s · upper ${latestDecision.metrics.upper}`}
            </div>
          </div>
        )}
      </div>
      <div className="rail-section">
        <div className="rail-title"><span>XY 轨迹</span><span className="mono" style={{ fontSize: 9 }}>{bundle.map ? bundle.map.toUpperCase() : 'UNKNOWN'}</span></div>
        <TrajectoryMini bundle={bundle} />
      </div>
      <div className="rail-section">
        <div className="rail-title"><span>录包信息</span><span className="tag">{bundle.storage}</span></div>
        <div className="kv">
          <span className="k">模型</span><span className="v" style={{ fontSize: 10 }}>{bundle.model.name || '—'}</span>
          <span className="k">MD5</span><span className="v" style={{ fontSize: 10 }}>{bundle.model.md5 ? bundle.model.md5.slice(0, 10) : '—'}</span>
          <span className="k">Git</span><span className="v" style={{ fontSize: 10 }}>{bundle.git_commit || '—'}</span>
          <span className="k">参数</span><span className="v" style={{ fontSize: 10 }}>{bundle.params_file.split('/').pop() || '—'}</span>
          <span className="k">话题 / 消息</span><span className="v">{bundle.topic_count} / {bundle.message_count}</span>
          <span className="k">解码错误</span><span className={`v ${Object.values(bundle.decode_errors).some((v) => v > 0) ? 'bad' : 'good'}`}>{Object.values(bundle.decode_errors).reduce((a, b) => a + b, 0)}</span>
        </div>
      </div>
      <div className="rail-section" style={{ borderBottom: 0 }}>
        <div className="rail-title"><span>数据来源</span><span className="tag">只读</span></div>
        <div style={{ display: 'flex', flexWrap: 'wrap', gap: 5 }}>
          <span className="tag confirmed">实车记录</span>
          <span className="tag" style={{ color: '#79a8e8', borderColor: 'rgba(121,168,232,.32)' }}>离线重建</span>
          <span className="tag inferred">分析推断</span>
          <span className="tag unavailable">不可用</span>
        </div>
        <div style={{ color: '#5c6574', fontSize: 9.5, lineHeight: 1.5, marginTop: 8 }}>
          视觉与异常指标为离线重建/推断；不能替代实车确认。
        </div>
      </div>
    </aside>
  )
}
