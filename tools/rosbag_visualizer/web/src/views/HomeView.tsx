import { useMemo } from 'react'
import { api } from '../api'
import type { RunBundle } from '../types'
import { fmtMetric } from '../lib/utils'

function sparkPath(points: [number, number][], width = 300, height = 72): string {
  if (!points.length) return ''
  const values = points.map((p) => p[1])
  const min = Math.min(...values), max = Math.max(...values)
  const span = Math.max(0.001, max - min)
  const step = width / Math.max(1, points.length - 1)
  return points.map((p, i) => `${i ? 'L' : 'M'}${(i * step).toFixed(1)},${(height - (p[1] - min) / span * (height - 10) - 5).toFixed(1)}`).join(' ')
}

function pathMap(points: [number, number, number, number, number, number, number][], width = 320, height = 140): string {
  if (!points.length) return ''
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity
  for (const point of points) {
    minX = Math.min(minX, point[1]); maxX = Math.max(maxX, point[1])
    minY = Math.min(minY, point[2]); maxY = Math.max(maxY, point[2])
  }
  const spanX = Math.max(0.1, maxX - minX), spanY = Math.max(0.1, maxY - minY)
  const scale = Math.min((width - 28) / spanX, (height - 24) / spanY)
  const ox = (width - spanX * scale) / 2, oy = (height - spanY * scale) / 2
  return points.map((point, i) => `${i ? 'L' : 'M'}${(ox + (point[1] - minX) * scale).toFixed(1)},${(height - oy - (point[2] - minY) * scale).toFixed(1)}`).join(' ')
}

export function HomeView({ bundle, onOpen }: { bundle: RunBundle; onOpen: (module: string) => void }) {
  const frameIndex = Math.min(bundle.frames.length - 1, Math.floor(bundle.frames.length * 0.42))
  const motions = bundle.series.odom_v?.points || []
  const speedPath = useMemo(() => sparkPath(motions), [motions])
  const trajPath = useMemo(() => pathMap(bundle.trajectory.points), [bundle.trajectory.points])
  const yellow = bundle.events.filter((event) => event.kind === 'yellow_trigger').length
  const digits = bundle.events.filter((event) => event.kind === 'digit_turn').length
  const startTimes = bundle.events.filter((event) => event.kind === 'start').map((event) => event.t)
  const firstStart = startTimes.length ? Math.min(...startTimes) : 0
  const lost = bundle.events.filter((event) => event.kind === 'state' && event.value === 'lost' && event.t >= firstStart - 0.05).length
  const end = bundle.events.filter((event) => event.kind === 'end_detected').length
  const crit = bundle.anomalies.filter((a) => a.severity === 'critical').length
  const yoloReady = bundle.availability.yolo?.state !== 'unavailable'

  return (
    <div className="home-scroll">
      <div className="home-pad">
        <section className="home-hero">
          <div className="hero-copy">
            <div className="hero-kicker"><span className="hero-spark">✦</span> AIC / OFFLINE DEBUG STUDIO</div>
            <h1>把每一次实车测试，<br /><em>变成下一次更快。</em></h1>
            <p>录包、视觉、决策、轨迹，收进一组可点击的卡片。先看结果，再打开过程。</p>
            <div className="hero-actions">
              <button className="hero-cta" onClick={() => onOpen('overview')}>进入同步回放 <span>↗</span></button>
              <span className="hero-note">{bundle.map?.toUpperCase() || 'UNKNOWN'} · {bundle.name}</span>
            </div>
          </div>
          <button className="hero-poster" onClick={() => onOpen('vision')} title="打开视觉回放">
            <div className="poster-frame">
              {bundle.frames.length ? <img src={api.frameUrl(bundle.id, frameIndex, 'raw')} alt="run frame" /> : <div className="poster-placeholder">NO FRAME</div>}
            </div>
            <div className="poster-stamp">RECORDED / {bundle.source === 'synthetic' ? 'SYNTHETIC' : 'REAL'}</div>
            <div className="poster-index">VOL. 01</div>
            <div className="poster-title">{bundle.summary.completed ? 'FINISH' : 'ANALYZE'}<br />THE RUN.</div>
          </button>
        </section>

        <section className="home-metrics">
          <div className="home-metric"><span>时长</span><strong>{fmtMetric(bundle.summary.duration, 1)}<small>s</small></strong></div>
          <div className="home-metric"><span>里程</span><strong>{fmtMetric(bundle.summary.distance_m, 2)}<small>m</small></strong></div>
          <div className="home-metric"><span>平均速度</span><strong>{fmtMetric(bundle.summary.mean_speed, 2)}<small>m/s</small></strong></div>
          <div className="home-metric"><span>完赛</span><strong className={bundle.summary.completed ? 'metric-good' : ''}>{bundle.summary.completed ? 'YES' : 'N/A'}</strong></div>
          <div className="home-metric"><span>异常</span><strong className={crit ? 'metric-bad' : bundle.anomalies.length ? 'metric-warn' : 'metric-good'}>{bundle.anomalies.length}</strong></div>
        </section>

        <section className="home-card-grid">
          <button className="home-card card-violet card-large" onClick={() => onOpen('vision')}>
            <div className="card-top"><span className="card-index">01 / VISION</span><span className="card-arrow">↗</span></div>
            <div className="card-poster-img">
              {bundle.frames.length ? <img src={api.frameUrl(bundle.id, frameIndex, 'overlay')} alt="vision overlay" /> : null}
            </div>
            <div className="card-bottom">
              <div><div className="card-title">视觉回放</div><div className="card-sub">原图 · 叠加 · 12 格全流程</div></div>
              <div className="card-stat">{bundle.frames.length}<small>frames</small></div>
            </div>
          </button>

          <button className="home-card card-paper" onClick={() => onOpen('motion')}>
            <div className="card-top"><span className="card-index">02 / MOTION</span><span className="card-arrow">↗</span></div>
            <div className="card-title paper-ink">运动控制</div>
            <div className="card-sub paper-sub">指令与实际 · 速度 / 角速度 / 曲率</div>
            <svg className="card-spark" viewBox="0 0 300 72" preserveAspectRatio="none"><path d={speedPath} fill="none" stroke="#15171d" strokeWidth="2" /></svg>
            <div className="card-kpis paper-ink"><span>{fmtMetric(bundle.summary.mean_speed, 2)} m/s</span><span>peak {fmtMetric(bundle.summary.peak_speed, 2)}</span></div>
          </button>

          <button className="home-card card-lime" onClick={() => onOpen('yolo')}>
            <div className="card-top"><span className="card-index">03 / YOLO</span><span className="card-arrow">↗</span></div>
            <div className="card-title paper-ink">数字决策</div>
            <div className="card-big">{yoloReady ? digits : '—'}<small>{yoloReady ? '次转向' : '未录制'}</small></div>
            <div className="card-kpis paper-ink"><span>{yoloReady ? '检测记录' : '当前录包不可用'}</span><span>{yoloReady ? '投票 / 拒绝 / 共识' : '支持 PerceptionTargets 后可查看'}</span></div>
          </button>

          <button className="home-card" onClick={() => onOpen('avoid')}>
            <div className="card-top"><span className="card-index">04 / AVOIDANCE</span><span className="card-arrow">↗</span></div>
            <div className="card-title">红障避让</div>
            <div className="card-sub">红锥 · 接触点 · 可通行走廊</div>
            <div className="card-big lime-text">{bundle.anomalies.filter((a) => a.rule === 'cone_collision_risk').length}<small>风险推断</small></div>
          </button>

          <button className="home-card" onClick={() => onOpen('state')}>
            <div className="card-top"><span className="card-index">05 / STATE</span><span className="card-arrow">↗</span></div>
            <div className="card-title">状态机</div>
            <div className="card-sub">黄线 · END · T 区 · MUX</div>
            <div className="card-kpis"><span>{yellow} 黄线</span><span>{end} END</span><span>{lost} 丢线</span></div>
          </button>

          <button className="home-card card-page" onClick={() => onOpen('trajectory')}>
            <div className="card-top"><span className="card-index">06 / TRAJECTORY</span><span className="card-arrow">↗</span></div>
            <div className="card-title paper-ink">轨迹 / 弯道</div>
            <svg className="card-map" viewBox="0 0 320 140" preserveAspectRatio="xMidYMid meet"><path d={trajPath} fill="none" stroke="#15171d" strokeWidth="2" /></svg>
            <div className="card-sub paper-sub">{bundle.trajectory.curve_segments.length} 个弯道区间 · {fmtMetric(bundle.summary.distance_m, 2)} m</div>
          </button>

          <button className="home-card card-violet-soft" onClick={() => onOpen('compare')}>
            <div className="card-top"><span className="card-index">07 / COMPARE</span><span className="card-arrow">↗</span></div>
            <div className="card-title">Baseline / Experiment</div>
            <div className="card-sub">完赛 · 参数 Diff · 双画面同步</div>
            <div className="card-big lime-text">{bundle.anomalies.length}<small>异常</small></div>
          </button>

          <button className="home-card" onClick={() => onOpen('data')}>
            <div className="card-top"><span className="card-index">08 / DATA</span><span className="card-arrow">↗</span></div>
            <div className="card-title">数据与参数</div>
            <div className="card-sub">{bundle.topic_count} topics · {bundle.message_count} messages</div>
            <div className="card-kpis"><span>{(bundle.params_file.split('/').pop() || '—').replace('.yaml', '')}</span><span>{bundle.storage}</span></div>
          </button>
        </section>
      </div>
    </div>
  )
}
