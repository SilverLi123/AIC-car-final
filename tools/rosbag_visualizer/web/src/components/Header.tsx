import type { RunBundle, RunSummary } from '../types'
import { fmtMetric } from '../lib/utils'

export function Header({
  runs, currentId, bundle, onSelect, onImport, onExport,
}: {
  runs: RunSummary[]
  currentId: string
  bundle: RunBundle | null
  onSelect: (id: string) => void
  onImport: () => void
  onExport: () => void
}) {
  const isSynthetic = bundle?.source === 'synthetic'
  return (
    <header className="topbar">
      <div className="brand">
        <span className="brand-mark">AIC</span>
        <div>
          <div className="brand-title">Debug Studio</div>
          <div className="brand-sub">OFFLINE ROBOT WORKBENCH</div>
        </div>
      </div>
      <select className="run-select" value={currentId} onChange={(event) => onSelect(event.target.value)}>
        {runs.map((run) => (
          <option value={run.id} key={run.id}>{run.name}</option>
        ))}
      </select>
      {bundle && (
        <span className={`brand-badge ${isSynthetic ? 'synthetic' : 'recorded'}`}>
          {isSynthetic ? 'SYNTHETIC 示例' : 'RECORDED'}
        </span>
      )}
      {bundle && (
        <div className="header-metrics">
          <div className="header-metric"><div className="label">时长</div><div className="value">{fmtMetric(bundle.summary.duration, 1)}<small>s</small></div></div>
          <div className="header-metric"><div className="label">里程</div><div className="value">{fmtMetric(bundle.summary.distance_m, 2)}<small>m</small></div></div>
          <div className="header-metric"><div className="label">平均速度</div><div className="value">{fmtMetric(bundle.summary.mean_speed, 2)}<small>m/s</small></div></div>
          <div className="header-metric"><div className="label">异常</div><div className="value" style={{ color: bundle.anomalies.some((a) => a.severity === 'critical') ? '#e2685e' : bundle.anomalies.length ? '#e5b568' : '#7fc79b' }}>{bundle.anomalies.length}</div></div>
          <div className="header-metric"><div className="label">完赛</div><div className="value" style={{ color: bundle.summary.completed ? '#7fc79b' : '#8c96a7' }}>{bundle.summary.completed ? 'YES' : 'N/A'}</div></div>
          <div className="header-metric"><div className="label">地图 / 参数</div><div className="value" style={{ fontSize: 11 }}>{(bundle.map || '—').toUpperCase()} · {(bundle.params_file.split('/').pop() || '—').replace('.yaml', '')}</div></div>
        </div>
      )}
      <div className="header-actions">
        <button className="btn" onClick={onExport}>导出 CSV</button>
        <button className="btn primary" onClick={onImport}>导入录包</button>
      </div>
    </header>
  )
}
