import { useMemo } from 'react'
import { Chart } from '../components/Chart'
import { Empty, Metric, Panel, SourceTag } from '../components/UI'
import { usePlayback } from '../lib/playback'
import { timeSeriesOption, COLORS } from '../lib/chartOptions'
import type { EventItem, RunBundle } from '../types'
import { eventTone, fmtMetric } from '../lib/utils'

const LANES: { key: string; label: string; kinds: string[] }[] = [
  { key: 'state', label: '巡线状态', kinds: ['state'] },
  { key: 'yellow', label: '黄线 / 制动', kinds: ['yellow_trigger', 'yellow_stop_start', 'yellow_stop_end', 'yellow_clear', 'reverse_brake', 'reverse_brake_end', 'reverse_brake_skip'] },
  { key: 'digit', label: '数字决策', kinds: ['digit_turn', 'digit_skip', 'digit_rollover'] },
  { key: 'tmerge', label: 'T 区 / 终点', kinds: ['t_merge_arm', 't_merge_wall', 't_merge_done', 'end_detected', 'lap_reset'] },
  { key: 'mux', label: 'MUX 控制权', kinds: ['mux'] },
]

export function StateView({ bundle, activeAnomaly }: { bundle: RunBundle; activeAnomaly: string | null }) {
  const player = usePlayback()
  const events = bundle.events
  const timelineDuration = bundle.duration || 1
  const yellowTriggers = events.filter((event) => event.kind === 'yellow_trigger')
  const endEvents = events.filter((event) => event.kind === 'end_detected')
  const startTimes = events.filter((event) => event.kind === 'start').map((event) => event.t)
  const firstStart = startTimes.length ? Math.min(...startTimes) : 0
  const lost = events.filter((event) => event.kind === 'state' && event.value === 'lost' && event.t >= firstStart - 0.05)
  const tMerge = events.filter((event) => event.kind.startsWith('t_merge'))
  const muxCount = events.filter((event) => event.kind === 'mux').length
  const reverseCount = events.filter((event) => event.kind === 'reverse_brake').length
  const finishFrames = bundle.finish.frames || []
  const finishOption = useMemo(() => finishFrames.length ? timeSeriesOption({
    series: [
      { name: '黑条覆盖率', color: COLORS.amber, data: finishFrames.map((row: any) => [row.t, row.black_bar_coverage || 0]) },
      { name: 'END 蓝色比例', color: COLORS.blue, data: finishFrames.map((row: any) => [row.t, row.end_blue_ratio || 0]) },
    ],
    current: player.t,
    start: finishFrames.length ? Math.max(0, finishFrames[0].t - 2) : 0,
    end: finishFrames.length ? Math.min(bundle.duration, finishFrames[finishFrames.length - 1].t + 2) : bundle.duration,
    unit: '',
  }) : null, [finishFrames, player.t, bundle.duration])

  return (
    <div className="view-scroll">
      <div className="view-pad stack">
        <div className="section-title-row">
          <h2>行驶状态</h2>
          <span className="desc">统一事件时间轴：巡线 / 数字 / 红障 / 黄线 / END / T 区 / MUX</span>
          <span style={{ marginLeft: 'auto' }}><SourceTag source={bundle.source === 'synthetic' ? 'synthetic' : 'recorded'} /></span>
        </div>
        <div className="metric-row">
          <Metric label="黄线触发" value={yellowTriggers.length} />
          <Metric label="END 永停" value={endEvents.length} />
          <Metric label="丢线事件" value={lost.length} />
          <Metric label="反向制动" value={reverseCount} />
          <Metric label="T 区事件" value={tMerge.length} />
          <Metric label="MUX 切换" value={muxCount} />
          <Metric label="异常" value={bundle.anomalies.length} />
        </div>
        <Panel title="事件时间轴" subtitle="点击事件块跳转；灰色为 MUX 归属推断" actions={<span className="tag">滚动查看</span>}>
          <div className="panel-body">
            {LANES.map((lane) => {
              const laneEvents = events.filter((event) => lane.kinds.includes(event.kind))
              return (
                <div key={lane.key} style={{ display: 'flex', alignItems: 'center', gap: 8, height: 26 }}>
                  <span style={{ width: 78, fontSize: 10, color: 'var(--muted)', textAlign: 'right' }}>{lane.label}</span>
                  <div style={{ position: 'relative', flex: 1, height: 18, background: 'var(--panel-2)', border: '1px solid var(--line)', borderRadius: 2 }}>
                    {laneEvents.map((event, index) => {
                      const left = Math.max(0, Math.min(99.4, (event.t / timelineDuration) * 100))
                      const width = Math.max(0.3, Math.min(8, ((event.t_end - event.t) / timelineDuration) * 100))
                      return (
                        <div key={index} title={`${event.label} · ${event.t.toFixed(2)}s\n${event.detail}`}
                             onClick={() => player.seekEvent(event.t)}
                             style={{
                               position: 'absolute', left: `${left}%`, width: `${width}%`, top: 2, bottom: 2,
                               background: eventTone(event.kind), opacity: 0.78, borderRadius: 2, cursor: 'pointer',
                               border: event.t <= player.t && event.t_end >= player.t ? '1px solid #fff' : 'none',
                             }} />
                      )
                    })}
                    <div style={{ position: 'absolute', left: `${(player.t / timelineDuration) * 100}%`, top: -2, bottom: -2, width: 1, background: 'var(--accent)' }} />
                  </div>
                </div>
              )
            })}
            <div style={{ display: 'flex', alignItems: 'center', gap: 8, height: 26 }}>
              <span style={{ width: 78, fontSize: 10, color: 'var(--muted)', textAlign: 'right' }}>异常推断</span>
              <div style={{ position: 'relative', flex: 1, height: 18, background: 'var(--panel-2)', border: '1px solid var(--line)', borderRadius: 2 }}>
                {bundle.anomalies.map((anomaly) => (
                  <div key={anomaly.id} title={`${anomaly.title}\n${anomaly.description}`}
                       onClick={() => player.seekEvent(anomaly.jump_t)}
                       style={{
                         position: 'absolute', left: `${Math.min(99.4, (anomaly.t_start / timelineDuration) * 100)}%`,
                         width: `${Math.max(0.4, Math.min(10, (anomaly.duration / timelineDuration) * 100))}%`,
                         top: 2, bottom: 2, background: anomaly.severity === 'critical' ? 'var(--red)' : 'var(--accent)',
                         opacity: activeAnomaly === anomaly.id ? 1 : 0.62, borderRadius: 2, cursor: 'pointer',
                       }} />
                ))}
                <div style={{ position: 'absolute', left: `${(player.t / timelineDuration) * 100}%`, top: -2, bottom: -2, width: 1, background: 'var(--accent)' }} />
              </div>
            </div>
            <div style={{ display: 'flex', justifyContent: 'space-between', marginLeft: 86, marginTop: 4, fontFamily: 'ui-monospace, monospace', fontSize: 9, color: 'var(--dim)' }}>
              <span>0.0s</span><span>{(bundle.duration / 2).toFixed(1)}s</span><span>{bundle.duration.toFixed(1)}s</span>
            </div>
          </div>
        </Panel>
        <div className="grid-2">
          <Panel title="黄线制动指标" subtitle="由 /cmd_vel_stop 与 /odom 积分重建">
            <div className="panel-body" style={{ padding: 0 }}>
              {bundle.braking.length === 0 ? <Empty>未记录 /cmd_vel_stop，无法计算黄线制动。</Empty> : (
                <table className="table">
                  <thead><tr><th>触发</th><th>制动时长</th><th>前向滑行</th><th>最低速度</th><th>状态</th></tr></thead>
                  <tbody>
                    {bundle.braking.map((brake, index) => (
                      <tr key={index} className="clickable" onClick={() => player.seekEvent(brake.start)}>
                        <td className="mono">{brake.start.toFixed(2)}s</td>
                        <td className="mono">{fmtMetric(brake.brake_duration, 2)}s</td>
                        <td className="mono">{fmtMetric(brake.coast_m !== null ? brake.coast_m * 100 : null, 1)}cm</td>
                        <td className="mono">{fmtMetric(brake.min_speed, 3)}</td>
                        <td><span className="tag inferred">{brake.status === 'odom_stop_estimate' ? 'Odom 估计' : brake.status}</span></td>
                      </tr>
                    ))}
                  </tbody>
                </table>
              )}
            </div>
          </Panel>
          <Panel title="END 两层视觉终点" subtitle="黑条 + 蓝底白字；无日志则为不可用">
            <div className="panel-body">
              {endEvents.length === 0 ? <Empty>未记录 END 确认事件。可从黄线制动与终点图像继续分析；若录包未覆盖终点，不能判定为漏识别。</Empty> : endEvents.map((event, index) => (
                <div key={index}>
                  <div className="metric-row" style={{ marginBottom: 8 }}>
                    <Metric label="黑条覆盖率" value={fmtMetric(event.metrics.black_bar_coverage, 2)} />
                    <Metric label="END 蓝色比例" value={fmtMetric(event.metrics.end_blue_ratio, 2)} />
                    <Metric label="白字连通块" value={event.metrics.end_white_blobs ?? '—'} />
                    <Metric label="笔画跳变" value={event.metrics.end_white_transitions ?? '—'} />
                    <Metric label="确认帧数" value={event.metrics.confirm_frames ?? '—'} />
                  </div>
                  <div className="notice">阶段：{event.metrics.stage || '—'} · 来源：实车 /rosout 确认日志</div>
                </div>
              ))}
            </div>
          </Panel>
        </div>
        {finishOption && (
          <Panel title="END 重建趋势" subtitle="离线视觉重建的终点候选指标（非车端内部变量）">
            <div className="panel-body"><Chart option={finishOption as any} className="chart" onEvents={{ click: (params: any) => { const value = params?.value?.[0] ?? params?.axisValue; if (typeof value === 'number') player.seekEvent(value) } }} /></div>
          </Panel>
        )}
        <Panel title="全部事件" subtitle={`${events.length} 条 · 点击跳转`}>
          <div className="panel-body" style={{ padding: 0, maxHeight: 300, overflow: 'auto' }}>
            <table className="table">
              <thead><tr><th>时刻</th><th>类型</th><th>事件</th><th>来源</th><th>详情</th></tr></thead>
              <tbody>
                {events.map((event, index) => (
                  <tr key={index} className="clickable" onClick={() => player.seekEvent(event.t)}>
                    <td className="mono">{event.t.toFixed(2)}s</td>
                    <td className="mono">{event.kind}</td>
                    <td>{event.label}</td>
                    <td><span className={`tag ${event.source === 'recorded' ? 'confirmed' : 'inferred'}`}>{event.source === 'recorded' ? '实车' : '推断'}</span></td>
                    <td style={{ maxWidth: 520, whiteSpace: 'nowrap', overflow: 'hidden', textOverflow: 'ellipsis' }} title={event.detail}>{event.detail}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
        </Panel>
      </div>
    </div>
  )
}
