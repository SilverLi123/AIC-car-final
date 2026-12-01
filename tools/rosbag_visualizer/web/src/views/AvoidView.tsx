import { useEffect, useState } from 'react'
import { api } from '../api'
import { Chart } from '../components/Chart'
import { Empty, InfoNote, Metric, Panel, SourceTag, Spinner } from '../components/UI'
import { usePlayback } from '../lib/playback'
import { timeSeriesOption, COLORS } from '../lib/chartOptions'
import type { AvoidData, AvoidEpisode, RunBundle } from '../types'
import { fmtMetric } from '../lib/utils'

export function AvoidView({ bundle }: { bundle: RunBundle }) {
  const player = usePlayback()
  const [data, setData] = useState<AvoidData | null>(null)
  const [error, setError] = useState('')
  const [selected, setSelected] = useState<string | null>(null)
  useEffect(() => { api.avoid(bundle.id).then(setData).catch((err) => setError(String(err))) }, [bundle.id])
  if (error) return <div className="view-pad"><div className="error-text">{error}</div></div>
  if (!data) return <Spinner label="加载红障重建数据…" />
  if (!data.available) return <div className="view-scroll"><div className="view-pad stack"><div className="section-title-row"><h2>Avoidance · 红障避让</h2></div><div className="notice">{data.reason}</div></div></div>

  const riskPoints = data.frames.map((row) => [row.t, row.risk ?? 0] as [number, number])
  const bottomPoints = data.frames.map((row) => [row.t, row.bottom_ratio ?? 0] as [number, number])
  const areaPoints = data.frames.map((row) => [row.t, row.area_ratio ?? 0] as [number, number])
  const option = timeSeriesOption({
    series: [
      { name: '风险', color: COLORS.red, data: riskPoints },
      { name: '底部接触比', color: COLORS.orange, data: bottomPoints },
      { name: '面积比 ×20', color: COLORS.purple, data: areaPoints.map(([t, v]) => [t, v * 20]) },
    ], current: player.t, end: bundle.duration, unit: '',
  })
  const episodes = data.episodes
  const active = episodes.find((item) => item.id === selected) || episodes.find((item) => player.t >= item.start - 0.2 && player.t <= item.end + 0.2) || episodes[0] || null
  const maxRisk = Math.max(0, ...data.frames.map((row) => row.risk || 0))
  const maxYaw = Math.max(0, ...episodes.map((item) => item.max_abs_yaw || 0))
  const totalDuration = episodes.reduce((sum, item) => sum + item.duration, 0)
  const flips = episodes.reduce((sum, item) => sum + item.direction_flips, 0)

  return (
    <div className="view-scroll">
      <div className="view-pad stack">
        <div className="section-title-row">
          <h2>Avoidance · 红障避让</h2>
          <span className="desc">红锥 Mask / 接触点 / 可通行走廊 / 方向锁存 / 排斥力估计</span>
          <span style={{ marginLeft: 'auto' }}><SourceTag source="reconstructed" /></span>
        </div>
        <div className="metric-row">
          <Metric label="避让段" value={episodes.length} />
          <Metric label="总避让时长" value={fmtMetric(totalDuration, 1)} unit="s" />
          <Metric label="峰值风险" value={fmtMetric(maxRisk, 2)} />
          <Metric label="最大 |ω|" value={fmtMetric(maxYaw, 2)} unit="rad/s" />
          <Metric label="方向翻转" value={flips} />
          <Metric label="方向锁存段" value={episodes.filter((item) => item.direction_latched).length} />
        </div>
        <div className="split">
          <Panel title="红障风险曲线" subtitle="底部接触比 / 风险 / 面积比">
            <div className="panel-body"><Chart option={option as any} className="chart tall" onEvents={{ click: (params: any) => { const value = params?.value?.[0] ?? params?.axisValue; if (typeof value === 'number') player.seekEvent(value) } }} /></div>
          </Panel>
          <Panel title="避让段" subtitle="点击跳转" actions={<span className="tag">{episodes.length}</span>}>
            <div className="panel-body" style={{ padding: 0 }}>
              {episodes.length === 0 ? <Empty>未检测到红障目标。</Empty> : (
                <table className="table">
                  <thead><tr><th>#</th><th>时刻</th><th>方向</th><th>时长</th><th>max risk</th><th>max |ω|</th></tr></thead>
                  <tbody>
                    {episodes.map((episode) => (
                      <tr key={episode.id} className={`clickable ${active?.id === episode.id ? 'selected' : ''}`}
                          onClick={() => { setSelected(episode.id); player.seekEvent(episode.start) }}>
                        <td className="mono">{episode.id.replace('avoid-', '')}</td>
                        <td className="mono">{episode.start.toFixed(2)}s</td>
                        <td>{episode.direction === 'left' ? '左' : episode.direction === 'right' ? '右' : '—'}</td>
                        <td className="mono">{episode.duration.toFixed(2)}s</td>
                        <td className="mono">{episode.max_risk.toFixed(2)}</td>
                        <td className="mono">{fmtMetric(episode.max_abs_yaw, 2)}</td>
                      </tr>
                    ))}
                  </tbody>
                </table>
              )}
            </div>
          </Panel>
        </div>
        {active && <EpisodeDetail episode={active} data={data} bundle={bundle} />}
        <div className="grid-2">
          <Panel title="参数与限幅" subtitle="从随包 YAML 读取">
            <div className="panel-body">
              <table className="table">
                <tbody>
                  {Object.entries(data.params).map(([key, value]) => (
                    <tr key={key}><td className="mono" style={{ width: 220 }}>{key}</td><td className="mono">{String(value ?? '—')}</td></tr>
                  ))}
                </tbody>
              </table>
            </div>
          </Panel>
          <Panel title="数据限制与推断边界">
            <div className="panel-body"><ul className="limitation-list">{data.limitations.map((item) => <li key={item}>{item}</li>)}</ul>
              <InfoNote>地面投影与米制安全余量需要有效相机标定/地面 Homography；当前录包未提供，标为不可用。疑似撞锥是风险推断，并非实际碰撞计数。</InfoNote>
            </div>
          </Panel>
        </div>
      </div>
    </div>
  )
}

function EpisodeDetail({ episode, data, bundle }: { episode: AvoidEpisode; data: AvoidData; bundle: RunBundle }) {
  const player = usePlayback()
  const frames = data.frames.filter((row) => row.t >= episode.start - 0.1 && row.t <= episode.end + 0.1)
  const sample = frames.length ? [frames[0], frames[Math.floor(frames.length / 2)], frames[frames.length - 1]] : []
  return (
    <Panel title={`避让段 ${episode.id}`} subtitle={`${episode.start.toFixed(2)}s – ${episode.end.toFixed(2)}s · ${episode.kind}`} actions={<span className="tag inferred">重建</span>}>
      <div className="panel-body">
        <div className="grid-3" style={{ marginBottom: 10 }}>
          {sample.map((frame, index) => (
            <div key={index} style={{ border: '1px solid var(--line)', borderRadius: 4, overflow: 'hidden', background: '#07080a', cursor: 'pointer' }}
                 onClick={() => player.seekEvent(frame.t)}>
              <img src={api.frameUrl(bundle.id, frame.i, 'overlay')} style={{ width: '100%', display: 'block' }} />
              <div className="mono" style={{ fontSize: 9, color: '#676977', padding: '3px 5px' }}>t={frame.t.toFixed(2)}s · bottom {fmtMetric(frame.bottom_ratio, 2)} · risk {fmtMetric(frame.risk, 2)}</div>
            </div>
          ))}
        </div>
        <div className="metric-row">
          <Metric label="方向" value={episode.direction === 'left' ? '左' : episode.direction === 'right' ? '右' : '—'} />
          <Metric label="方向锁存" value={episode.direction_latched ? 'YES' : `翻转 ${episode.direction_flips}`} />
          <Metric label="max bottom" value={fmtMetric(episode.max_bottom_ratio, 2)} />
          <Metric label="max area" value={fmtMetric(episode.max_area_ratio * 100, 2)} unit="%" />
          <Metric label="max risk" value={fmtMetric(episode.max_risk, 2)} />
          <Metric label="min speed" value={fmtMetric(episode.min_speed, 2)} unit="m/s" />
          <Metric label="可通行宽度" value={fmtMetric((frames.find((frame) => frame.road_width != null)?.road_width || 0) * 100, 0)} unit="%" />
        </div>
      </div>
    </Panel>
  )
}
