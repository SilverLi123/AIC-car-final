import { useEffect, useMemo, useState } from 'react'
import { api } from '../api'
import { Empty, Metric, Panel, SourceTag, Spinner } from '../components/UI'
import { usePlayback } from '../lib/playback'
import type { RunBundle, RunSummary } from '../types'
import { binarySearchFrame, fmtMetric } from '../lib/utils'

function distanceAt(bundle: RunBundle, t: number): number {
  const points = bundle.trajectory.points
  let value = 0
  for (const point of points) { if (point[0] <= t) value = point[5]; else break }
  return value
}

function tForDistance(bundle: RunBundle, distance: number): number {
  const points = bundle.trajectory.points
  if (!points.length) return 0
  let best = points[0]
  for (const point of points) { if (Math.abs(point[5] - distance) < Math.abs(best[5] - distance)) best = point; else if (point[5] > distance) break }
  return best[0]
}

export function CompareView({ bundle, runs }: { bundle: RunBundle; runs: RunSummary[] }) {
  const player = usePlayback()
  const others = runs.filter((run) => run.id !== bundle.id)
  const preferred = others.find((run) => run.source === bundle.source && run.map === bundle.map) || others[0]
  const [selected, setSelected] = useState<string[]>(preferred ? [preferred.id] : [])
  const [secondaryId, setSecondaryId] = useState(preferred?.id || '')
  const [align, setAlign] = useState<'time' | 'distance' | 'progress' | 'event'>('time')
  const [data, setData] = useState<any>(null)
  const [bundles, setBundles] = useState<Record<string, RunBundle>>({})
  const [loading, setLoading] = useState(false)

  useEffect(() => {
    const next = preferred ? [preferred.id] : []
    setSelected(next)
    setSecondaryId(next[0] || '')
    setBundles({})
  }, [bundle.id])

  useEffect(() => {
    if (!selected.length) { setData(null); return }
    setLoading(true)
    api.compare([bundle.id, ...selected]).then(setData).finally(() => setLoading(false))
  }, [bundle.id, selected.join(',')])

  useEffect(() => {
    for (const id of selected) {
      if (!bundles[id]) api.run(id).then((item) => setBundles((current) => ({ ...current, [id]: item })))
    }
  }, [selected.join(',')])

  const secondary = bundles[secondaryId]
  const secondaryTime = useMemo(() => {
    if (!secondary) return 0
    if (align === 'time') return Math.min(player.t, secondary.duration)
    if (align === 'progress') return (player.t / Math.max(0.001, bundle.duration)) * secondary.duration
    if (align === 'event') {
      const kinds = new Set(['yellow_trigger', 'digit_turn', 't_merge_done', 'end_detected'])
      const primaryEvents = bundle.events.filter((event) => kinds.has(event.kind) && event.t <= player.t)
      const anchor = primaryEvents[primaryEvents.length - 1]
      if (anchor) {
        const match = secondary.events.find((event) => event.kind === anchor.kind)
        if (match) return Math.max(0, Math.min(secondary.duration, player.t - anchor.t + match.t))
      }
      return (player.t / Math.max(0.001, bundle.duration)) * secondary.duration
    }
    const primaryDistance = distanceAt(bundle, player.t)
    const total = bundle.summary.distance_m || 1
    return tForDistance(secondary, (primaryDistance / total) * (secondary.summary.distance_m || 0))
  }, [secondary, align, player.t, bundle])
  const secondaryFrame = secondary ? binarySearchFrame(secondary.frames.map((frame) => frame.t), secondaryTime) : 0
  const rows = data?.runs || []
  const currentRow = rows.find((row: any) => row.id === bundle.id)

  return (
    <div className="view-scroll">
      <div className="view-pad stack">
        <div className="section-title-row">
          <h2>录包对比</h2>
          <span className="desc">对照关键指标与同步画面</span>
          <span style={{ marginLeft: 'auto' }}><SourceTag source={bundle.source === 'synthetic' ? 'synthetic' : 'recorded'} /></span>
        </div>
        <Panel title="选择对比录包" subtitle="以当前录包为基准">
          <div className="panel-body">
            <div className="chips">
              <span className="chip active">基准 · {bundle.name}</span>
              {others.map((run) => (
                <button key={run.id} className={`chip ${selected.includes(run.id) ? 'active' : ''}`}
                        onClick={() => setSelected(selected.includes(run.id) ? selected.filter((id) => id !== run.id) : [...selected, run.id])}>
                  {run.name}
                </button>
              ))}
            </div>
            {others.length === 0 && <div style={{ color: 'var(--dim)', fontSize: 11, marginTop: 8 }}>仅导入了一个录包；导入第二个录包后可对比。</div>}
          </div>
        </Panel>
        {loading && <Spinner label="计算对比指标…" />}
        {data && (
          <>
            <Panel title="关键指标对比" subtitle="推断类指标单独标注">
              <div className="panel-body" style={{ padding: 0, overflow: 'auto' }}>
                <table className="table compare-table">
                  <thead><tr><th>指标</th>{rows.map((row: any) => <th key={row.id}>{row.name}</th>)}</tr></thead>
                  <tbody>
                    {[
                      ['完赛', (row: any) => row.completed ? '已确认' : '未确认'],
                      ['时长 (s)', (row: any) => fmtMetric(row.duration, 2)],
                      ['里程 (m)', (row: any) => fmtMetric(row.distance_m, 2)],
                      ['平均速度 (m/s)', (row: any) => fmtMetric(row.mean_speed, 2)],
                      ['峰值速度 (m/s)', (row: any) => fmtMetric(row.peak_speed, 2)],
                      ['平均曲率 (rad/m)', (row: any) => fmtMetric(row.mean_curvature, 3)],
                      ['峰值曲率 (rad/m)', (row: any) => fmtMetric(row.peak_curvature, 3)],
                      ['黄线触发', (row: any) => row.yellow_triggers],
                      ['END 永停', (row: any) => row.end_detected ? '已记录' : '未记录'],
                      ['丢线事件', (row: any) => row.lost_events],
                      ['摆动异常', (row: any) => row.sway_events],
                      ['疑似撞锥（推断）', (row: any) => row.cone_risk_events],
                      ['避让段', (row: any) => row.avoid_episodes],
                      ['黄线制动段', (row: any) => row.brake_episodes],
                      ['最大滑行 (m)', (row: any) => fmtMetric(row.max_coast_m, 3)],
                      ['数字决策', (row: any) => `${row.digit_decisions} · ${row.digit_turns.join(',') || '—'}`],
                      ['T 区事件', (row: any) => row.t_merge_events],
                      ['Git commit', (row: any) => row.git_commit],
                      ['YOLO 模型', (row: any) => row.model],
                      ['参数文件', (row: any) => (row.params_file || '—').split('/').pop()],
                    ].map(([label, render]: any) => (
                      <tr key={label}><td>{label}</td>{rows.map((row: any) => <td key={row.id} className="mono">{render(row)}</td>)}</tr>
                    ))}
                  </tbody>
                </table>
              </div>
            </Panel>
            {data.param_diffs?.map((diff: any, index: number) => {
              const target = rows.find((row: any) => row.id === diff.experiment)
              return (
                <details key={diff.experiment ?? index} className="analysis-disclosure">
                  <summary>参数差异 · {target?.name || diff.experiment}（{diff.params.length} 项）</summary>
                  <div className="panel panel-body" style={{ padding: 0, maxHeight: 300, overflow: 'auto' }}>
                    {diff.params.length === 0 ? <Empty>参数快照完全一致。</Empty> : (
                      <table className="table">
                        <thead><tr><th>参数</th><th>基准</th><th>对比</th></tr></thead>
                        <tbody>{diff.params.map((item: any) => (
                          <tr key={item.key}><td className="mono">{item.key}</td><td className="mono">{String(item.baseline ?? '—')}</td><td className="mono" style={{ color: 'var(--accent)' }}>{String(item.experiment ?? '—')}</td></tr>
                        ))}</tbody>
                      </table>
                    )}
                  </div>
                </details>
              )
            })}
            {others.length > 0 && (
              <Panel title="双画面同步回放" subtitle="时间 / 里程 / 进度对齐" actions={
                <div style={{ display: 'flex', gap: 6 }}>
                  <select className="compare-select" value={align} onChange={(event) => setAlign(event.target.value as any)}>
                    <option value="time">按时间对齐</option><option value="distance">按累计里程对齐</option><option value="progress">按进度对齐</option><option value="event">按关键事件对齐</option>
                  </select>
                  <select className="compare-select" value={secondaryId} onChange={(event) => setSecondaryId(event.target.value)}>
                    {others.filter((run) => selected.includes(run.id)).map((run) => <option key={run.id} value={run.id}>{run.name}</option>)}
                  </select>
                </div>
              }>
                <div className="panel-body">
                  {!secondary ? <Spinner label="加载对比录包…" /> : (
                    <>
                      <div className="dual-frames">
                        <div className="dual-frame">
                          <img src={api.frameUrl(bundle.id, player.frameIndex, 'raw')} />
                          <span className="label">基准 · {bundle.name} · t={player.t.toFixed(2)}s</span>
                        </div>
                        <div className="dual-frame">
                          <img src={api.frameUrl(secondary.id, secondaryFrame, 'raw')} />
                          <span className="label">对比 · {secondary.name} · t={secondaryTime.toFixed(2)}s</span>
                        </div>
                      </div>
                      <div className="metric-row" style={{ marginTop: 9 }}>
                        <Metric label="基准录包平均速度" value={fmtMetric(currentRow?.mean_speed, 2)} unit="m/s" />
                        <Metric label="对比录包平均速度" value={fmtMetric(secondary.summary?.mean_speed, 2)} unit="m/s" />
                        <Metric label="对齐误差" value={align === 'time' ? '0.00' : fmtMetric(Math.abs(secondaryTime - Math.min(player.t, secondary.duration)), 2)} unit="s" />
                        <Metric label="里程对齐方式" value={align === 'distance' ? 'ODOM' : align === 'progress' ? 'PROGRESS' : 'TIME'} />
                      </div>
                    </>
                  )}
                </div>
              </Panel>
            )}
          </>
        )}
      </div>
    </div>
  )
}
