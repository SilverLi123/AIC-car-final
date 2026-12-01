import { useEffect, useState } from 'react'
import { api } from '../api'
import { Chart } from '../components/Chart'
import { Empty, Metric, Panel, SourceTag, Spinner } from '../components/UI'
import { usePlayback } from '../lib/playback'
import type { DetectionFrame, RunBundle, YoloData } from '../types'
import { binarySearchFrame, fmtMetric } from '../lib/utils'
import { COLORS } from '../lib/chartOptions'

const DIGIT_COLORS = [COLORS.amber, COLORS.blue, COLORS.green, COLORS.red, COLORS.purple, COLORS.orange, '#407c72', COLORS.muted]

export function YoloView({ bundle }: { bundle: RunBundle }) {
  const player = usePlayback()
  const [data, setData] = useState<YoloData | null>(null)
  const [error, setError] = useState('')
  useEffect(() => {
    api.yolo(bundle.id).then(setData).catch((err) => setError(String(err)))
  }, [bundle.id])
  if (error) return <div className="view-pad"><div className="error-text">{error}</div></div>
  if (!data) return <Spinner label="加载 YOLO 检测与决策…" />
  if (!data.available) {
    return (
      <div className="view-scroll"><div className="view-pad stack">
        <div className="section-title-row"><h2>数字识别与转向</h2><SourceTag source="unavailable" /></div>
        <div className="notice">{data.reason || '录包不包含 PerceptionTargets。'}</div>
        <Panel title="数据限制"><div className="panel-body"><ul className="limitation-list">{data.limitations.map((item) => <li key={item}>{item}</li>)}</ul></div></Panel>
      </div></div>
    )
  }
  const detectionTimes = data.detections.map((frame) => frame.t)
  const index = binarySearchFrame(detectionTimes, player.t)
  const current: DetectionFrame | undefined = data.detections[index]
  const fresh = current && Math.abs(current.t - player.t) < 0.2
  const digitObs = data.detections.flatMap((frame) => frame.items.filter((item) => item.digit !== null).map((item) => ({ ...item, t: frame.t })))
  const scatterOption = ({
    animation: false,
    backgroundColor: 'transparent',
    grid: { left: 42, right: 12, top: 18, bottom: 34 },
    tooltip: { trigger: 'item', backgroundColor: '#fcfaf5', borderColor: COLORS.grid, textStyle: { color: COLORS.text, fontSize: 10 } },
    xAxis: { type: 'value' as const, name: 's', max: bundle.duration, axisLabel: { color: COLORS.text, fontSize: 9 }, splitLine: { lineStyle: { color: COLORS.grid } } },
    yAxis: { type: 'value' as const, min: 0, max: 1, name: '置信度', axisLabel: { color: COLORS.text, fontSize: 9 }, splitLine: { lineStyle: { color: COLORS.grid } } },
    dataZoom: [{ type: 'inside' as const, xAxisIndex: 0 }],
    series: [1, 2, 3, 4, 5, 6, 7, 8].map((digit) => ({
      name: String(digit), type: 'scatter' as const, symbolSize: 5,
      itemStyle: { color: DIGIT_COLORS[digit - 1], opacity: 0.85 },
      data: digitObs.filter((item) => item.digit === digit).map((item) => [item.t, item.confidence, item.cx, item.cy]),
    })),
  })
  const decisionRows = data.decisions || []
  return (
    <div className="view-scroll">
      <div className="view-pad stack">
        <div className="section-title-row">
          <h2>数字识别与转向</h2>
          <span className="desc">检测来自 /hobot_dnn_detection；控制器决策来自 [digit turn]/[digit skip] 日志</span>
          <span style={{ marginLeft: 'auto' }}><SourceTag source={bundle.source === 'synthetic' ? 'synthetic' : 'recorded'} /></span>
        </div>
        <div className="metric-row">
          <Metric label="检测消息" value={data.stats?.messages ?? '—'} />
          <Metric label="观测框" value={data.stats?.observations ?? '—'} />
          <Metric label="数字观测" value={data.stats?.digit_observations ?? '—'} />
          <Metric label="多帧轨迹" value={data.stats?.tracks ?? '—'} />
          <Metric label="控制器决策" value={data.stats?.decisions ?? '—'} />
          <Metric label="平均置信度" value={fmtMetric(data.stats?.mean_confidence, 3)} />
        </div>
        <div className="split">
          <div className="stack">
            <Panel title="数字检测时间线" subtitle="每个点为一帧中的一个数字检测框">
              <div className="panel-body"><Chart option={scatterOption as any} className="chart" /></div>
            </Panel>
            <Panel title="控制器决策" subtitle="仅在日志存在时显示；检测记录本身不等于控制器选择" actions={<SourceTag source={bundle.source === 'synthetic' ? 'synthetic' : 'recorded'} />}>
              <div className="panel-body" style={{ padding: 0 }}>
                {decisionRows.length === 0 ? <Empty>无 [digit turn]/[digit skip] 日志，控制器决策不可恢复。</Empty> : (
                  <table className="table">
                    <thead><tr><th>时刻</th><th>类型</th><th>数字</th><th>conf</th><th>share</th><th>x_diff</th><th>y_diff</th><th>tracks</th><th>模式 / 拒绝</th></tr></thead>
                    <tbody>
                      {decisionRows.map((event, i) => (
                        <tr key={i} className="clickable" onClick={() => player.seekEvent(event.t)}>
                          <td className="mono">{event.t.toFixed(2)}s</td>
                          <td>{event.kind === 'digit_turn' ? '转向' : event.kind === 'digit_skip' ? '跳过' : event.kind}</td>
                          <td className="mono">{event.metrics.digit ?? '—'}</td>
                          <td className="mono">{fmtMetric(event.metrics.confidence ?? event.metrics.conf, 2)}</td>
                          <td className="mono">{fmtMetric(event.metrics.share, 2)}</td>
                          <td className="mono">{fmtMetric(event.metrics.x_diff, 2)}</td>
                          <td className="mono">{fmtMetric(event.metrics.y_diff, 2)}</td>
                          <td className="mono">{event.metrics.tracks ?? '—'}</td><td style={{ fontSize: 9.5 }}>{event.metrics.reject_reason || event.metrics.mode || '—'}</td>
                        </tr>
                      ))}
                    </tbody>
                  </table>
                )}
              </div>
            </Panel>
          </div>
          <div className="stack">
            <Panel title="当前帧检测" subtitle={fresh ? `t=${current?.t.toFixed(2)}s` : '当前时刻附近无检测'}>
              <div className="panel-body">
                <div style={{ position: 'relative', aspectRatio: '4 / 3', background: '#07080a', borderRadius: 4, overflow: 'hidden' }}>
                  <img src={api.frameUrl(bundle.id, player.frameIndex, 'raw')} style={{ width: '100%', height: '100%', objectFit: 'contain' }} />
                  {fresh && current?.items.map((item, i) => (
                    <div key={i} className="det-box" style={{ left: `${(item.x / 640) * 100}%`, top: `${(item.y / 480) * 100}%`, width: `${(item.w / 640) * 100}%`, height: `${(item.h / 480) * 100}%` }}>
                      <span>{item.label} {item.confidence.toFixed(2)}</span>
                    </div>
                  ))}
                </div>
                <table className="table" style={{ marginTop: 8 }}>
                  <thead><tr><th>label</th><th>conf</th><th>cx</th><th>cy</th><th>w×h</th></tr></thead>
                  <tbody>
                    {fresh && current?.items.length ? current.items.map((item, i) => (
                      <tr key={i}><td className="mono">{item.label}</td><td className="mono">{item.confidence.toFixed(2)}</td><td className="mono">{item.cx.toFixed(3)}</td><td className="mono">{item.cy.toFixed(3)}</td><td className="mono">{item.w}×{item.h}</td></tr>
                    )) : <tr><td colSpan={5} style={{ textAlign: 'center', color: 'var(--dim)' }}>无</td></tr>}
                  </tbody>
                </table>
              </div>
            </Panel>
            <Panel title="多帧目标关联" subtitle="离线空间最近邻关联（推断）">
              <div className="panel-body">
                <table className="table">
                  <thead><tr><th>track</th><th>labels</th><th>obs</th><th>变化</th><th>持续</th></tr></thead>
                  <tbody>
                    {data.tracks.filter((track) => Object.keys(track.label_counts).some((label) => /^\d|^D\d/.test(label))).map((track) => (
                      <tr key={track.id} className="clickable" onClick={() => player.seekEvent(track.first_t)}>
                        <td className="mono">{track.id}</td>
                        <td className="mono">{Object.entries(track.label_counts).map(([k, v]) => `${k}:${v}`).join(' ')}</td>
                        <td className="mono">{track.observations.length}</td>
                        <td className="mono">{track.label_changes}</td>
                        <td className="mono">{(track.last_t - track.first_t).toFixed(2)}s</td>
                      </tr>
                    ))}
                  </tbody>
                </table>
                <div className="notice" style={{ marginTop: 8 }}>
                  投票/共识：控制器内部 track/vote 状态不可从录包恢复；下表是检测记录的离线滑动共识（推断），不是控制器内部投票。
                  <br />Ring 数字通过与里程计交接状态：<span className="tag unavailable">Unavailable</span>（录包无 /aic_debug/digit 专用交接字段）。
                </div>
                <table className="table" style={{ marginTop: 8 }}>
                  <thead><tr><th>track</th><th>离线共识 winner</th><th>share</th><th>观测数</th></tr></thead>
                  <tbody>
                    {data.tracks.filter((track) => track.consensus.length).map((track) => {
                      const last = track.consensus[track.consensus.length - 1]
                      return <tr key={track.id}><td className="mono">{track.id}</td><td className="mono">{last.winner}</td><td className="mono">{last.share.toFixed(2)}</td><td className="mono">{last.count}</td></tr>
                    })}
                  </tbody>
                </table>
              </div>
            </Panel>
          </div>
        </div>
        <Panel title="数据限制"><div className="panel-body"><ul className="limitation-list">{data.limitations.map((item) => <li key={item}>{item}</li>)}</ul></div></Panel>
      </div>
    </div>
  )
}
