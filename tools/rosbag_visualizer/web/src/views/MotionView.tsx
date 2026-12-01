import { useMemo, useState } from 'react'
import { Chart } from '../components/Chart'
import { Metric, Panel, SourceTag } from '../components/UI'
import { usePlayback } from '../lib/playback'
import { timeSeriesOption, COLORS } from '../lib/chartOptions'
import type { RunBundle } from '../types'
import { fmtMetric, importantEvents } from '../lib/utils'

const SIGNAL_ORDER = [
  'odom_v', 'cmd_v', 'follower_v', 'avoid_v', 'detection_v', 'stop_v',
  'odom_w', 'cmd_w', 'follower_w', 'avoid_w', 'detection_w',
  'odom_accel', 'odom_lat_accel', 'odom_heading', 'odom_steer_accum',
  'odom_distance', 'odom_curvature', 'track_error', 'centroid_x', 'centroid_y',
  'imu_ax', 'imu_ay', 'imu_gz',
]

export function MotionView({ bundle }: { bundle: RunBundle }) {
  const player = usePlayback()
  const [selected, setSelected] = useState(
    () => bundle.series.odom_accel ? 'odom_accel' : SIGNAL_ORDER.find((key) => bundle.series[key]) ?? '',
  )
  const [expanded, setExpanded] = useState(false)
  const markers = useMemo(() => importantEvents(bundle.events), [bundle.events])
  const series = bundle.series
  const click = (params: any) => {
    const value = params?.value?.[0] ?? params?.axisValue
    if (typeof value === 'number') player.seekEvent(value)
  }
  const speedOption = timeSeriesOption({
    series: [
      { name: '实际', color: COLORS.green, data: series.odom_v?.points || [] },
      { name: '指令', color: COLORS.amber, data: series.cmd_v?.points || [], dashed: true },
    ],
    events: markers, current: player.t, end: bundle.duration, unit: 'm/s',
  })
  const yawOption = timeSeriesOption({
    series: [
      { name: '实际', color: COLORS.blue, data: series.odom_w?.points || [] },
      { name: '指令', color: COLORS.amber, data: series.cmd_w?.points || [], dashed: true },
    ],
    events: markers, current: player.t, end: bundle.duration, unit: 'rad/s',
  })
  const accelOption = expanded ? timeSeriesOption({
    series: [
      { name: '纵向加速度', color: COLORS.orange, data: series.odom_accel?.points || [] },
      { name: '侧向加速度', color: COLORS.purple, data: series.odom_lat_accel?.points || [] },
    ],
    events: markers, current: player.t, end: bundle.duration, unit: 'm/s²',
  }) : null
  const curvatureOption = expanded ? timeSeriesOption({
    series: [
      { name: '曲率', color: COLORS.amber, data: series.odom_curvature?.points || [] },
      { name: '累计转向角', color: COLORS.blue, data: series.odom_steer_accum?.points || [], dashed: true },
    ],
    events: markers, current: player.t, end: bundle.duration, unit: 'rad',
  }) : null
  const selectedSignal = series[selected]
  const selectedOption = expanded && selectedSignal ? timeSeriesOption({
    series: [{ name: selectedSignal.label, color: COLORS.amber, data: selectedSignal.points }],
    events: markers, current: player.t, end: bundle.duration, unit: selectedSignal.unit,
  }) : null
  const peakLat = useMemo(() => series.odom_lat_accel?.points.reduce((peak, [, value]) => Math.max(peak, value), 0), [series])
  const peakAccel = useMemo(() => series.odom_accel?.points.reduce((peak, [, value]) => Math.max(peak, Math.abs(value)), 0), [series])
  const totalSteer = (series.odom_steer_accum?.points || []).slice(-1)[0]?.[1]
  const control = bundle.params?.line_follower_node || {}

  return (
    <div className="view-scroll">
      <div className="view-pad stack">
        <div className="section-title-row">
          <h2>运动控制</h2>
          <span className="desc">{bundle.capture === 'telemetry' ? '车端遥测副本 · 点按曲线定位' : '点按曲线定位到对应时刻'}</span>
          <span style={{ marginLeft: 'auto' }}><SourceTag source={bundle.source === 'synthetic' ? 'synthetic' : 'recorded'} /></span>
        </div>
        <div className="metric-row">
          <Metric label="平均速度" value={fmtMetric(bundle.summary.mean_speed, 2)} unit="m/s" />
          <Metric label="峰值速度" value={fmtMetric(bundle.summary.peak_speed, 2)} unit="m/s" />
        </div>
        <div className="charts-grid">
          <div className="chart-card">
            <div className="chart-head"><span className="chart-title">线速度</span><span className="chart-unit">m/s · 实际与指令</span></div>
            <Chart option={speedOption} onEvents={{ click }} />
          </div>
          <div className="chart-card">
            <div className="chart-head"><span className="chart-title">角速度</span><span className="chart-unit">rad/s · 实际与指令</span></div>
            <Chart option={yawOption} onEvents={{ click }} />
          </div>
        </div>
        <details className="analysis-disclosure" onToggle={(event) => setExpanded(event.currentTarget.open)}>
          <summary>更多运动曲线与参数</summary>
          {expanded && accelOption && curvatureOption && (
            <div className="stack">
              <div className="metric-row">
                <Metric label="平均角速度（绝对值）" value={fmtMetric(bundle.summary.mean_abs_yaw_rate, 2)} unit="rad/s" />
                <Metric label="累计转向角" value={fmtMetric(totalSteer, 1)} unit="rad" />
                <Metric label="峰值纵向加速度" value={fmtMetric(peakAccel, 2)} unit="m/s²" />
                <Metric label="峰值侧向加速度" value={fmtMetric(peakLat, 2)} unit="m/s²" />
                <Metric label="里程" value={fmtMetric(bundle.summary.distance_m, 2)} unit="m" />
                {control.kp !== undefined && <Metric label="kp / kd" value={`${fmtMetric(control.kp, 2)} / ${fmtMetric(control.kd, 2)}`} />}
                {control.max_yaw_rate !== undefined && <Metric label="角速度上限" value={fmtMetric(control.max_yaw_rate, 2)} unit="rad/s" />}
              </div>
              <div className="charts-grid">
                <div className="chart-card">
                  <div className="chart-head"><span className="chart-title">加速度估计</span><span className="chart-unit">m/s² · 由 Odom 差分</span></div>
                  <Chart option={accelOption} onEvents={{ click }} />
                </div>
                <div className="chart-card">
                  <div className="chart-head"><span className="chart-title">曲率 / 累计转向</span><span className="chart-unit">rad/m · rad</span></div>
                  <Chart option={curvatureOption} onEvents={{ click }} />
                </div>
              </div>
              <Panel title="曲线选择器" subtitle="选择记录中可用的信号">
                <div className="panel-body">
                  <div className="chips" style={{ marginBottom: 8 }}>
                    {SIGNAL_ORDER.filter((key) => series[key]).map((key) => (
                      <button key={key} className={`chip ${selected === key ? 'active' : ''}`} onClick={() => setSelected(key)}>
                        {series[key].label}
                      </button>
                    ))}
                  </div>
                  {selectedOption && selectedSignal ? (
                    <>
                      <div style={{ display: 'flex', alignItems: 'center', gap: 10, margin: '2px 2px 2px' }}>
                        <span style={{ fontSize: 11 }}>{selectedSignal.label}</span>
                        <span className="mono" style={{ fontSize: 9, color: 'var(--dim)' }}>{selectedSignal.topic || 'derived'} · {selectedSignal.unit || 'normalized'}</span>
                        <span style={{ marginLeft: 'auto' }}><SourceTag source={selectedSignal.source} /></span>
                      </div>
                      <Chart option={selectedOption} className="chart" onEvents={{ click }} />
                    </>
                  ) : <div className="empty-state">该信号不可用。</div>}
                </div>
              </Panel>
            </div>
          )}
        </details>
      </div>
    </div>
  )
}
