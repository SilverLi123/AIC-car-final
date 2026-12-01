import type { RunBundle, RunSummary } from '../types'

export function Header({
  runs, currentId, bundle, onSelect, onImport, onExport, onHome, home,
}: {
  runs: RunSummary[]
  currentId: string
  bundle: RunBundle | null
  onSelect: (id: string) => void
  onImport: () => void
  onExport: () => void
  onHome: () => void
  home: boolean
}) {
  const isSynthetic = bundle?.source === 'synthetic'
  return (
    <header className="topbar">
      <button className={`brand ${home ? 'brand-home' : ''}`} onClick={onHome} title="返回工作台">
        <span className="brand-mark">AIC</span>
        <div>
          <div className="brand-title">Debug Studio</div>
          <div className="brand-sub">OFFLINE ROBOT WORKBENCH</div>
        </div>
      </button>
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
        <span className="header-context">
          {(bundle.map || '—').toUpperCase()} · {(bundle.params_file.split('/').pop() || '—').replace('.yaml', '')}
        </span>
      )}
      <div className="header-actions">
        <button className="btn ghost" onClick={onExport}>导出 CSV</button>
        <button className="btn primary" onClick={onImport}>＋ 导入录包</button>
      </div>
    </header>
  )
}
