import { useEffect, useRef } from 'react'
import type { RunSummary } from '../types'
import { ANALYSIS, type Analysis, type StudioView } from '../lib/reviewEvents'
import { Icon } from './Icon'

export function Header({ runs, currentId, module, onSelect, onImport, onNavigate, hasRun }: {
  runs: RunSummary[]
  currentId: string
  module: StudioView
  onSelect: (id: string) => void
  onImport: () => void
  onNavigate: (view: StudioView) => void
  hasRun: boolean
}) {
  const tools = useRef<HTMLDetailsElement>(null)
  const toolsToggle = useRef<HTMLElement>(null)
  const home = module === 'home'

  useEffect(() => {
    const closeOutside = (event: PointerEvent) => {
      if (tools.current?.open && !tools.current.contains(event.target as Node)) tools.current.open = false
    }
    document.addEventListener('pointerdown', closeOutside)
    return () => document.removeEventListener('pointerdown', closeOutside)
  }, [])

  function navigate(view: StudioView) {
    if (tools.current) tools.current.open = false
    onNavigate(view)
  }

  return (
    <header className="topbar">
      <div className="topbar-inner">
        <button className="brand" type="button" aria-label="AIC Debug Studio，返回录包回放" onClick={() => navigate('home')}>
          <span className="brand-mark">AIC</span>
          <span className="brand-title">Debug Studio</span>
        </button>
        <nav className="top-nav" aria-label="工作台导航">
          <button type="button" className="top-nav-item" aria-current={home ? 'page' : undefined} onClick={() => navigate('home')}>回放</button>
          {hasRun && (
            <details className="analysis-menu" ref={tools} onKeyDown={(event) => {
              if (event.key === 'Escape' && tools.current?.open) {
                tools.current.open = false
                toolsToggle.current?.focus()
              }
            }}>
              <summary className="top-nav-item" ref={toolsToggle} aria-current={!home && module !== 'car' ? 'page' : undefined}>
                分析工具 <Icon name="chevron" size={13} />
              </summary>
              <div className="analysis-links">
                {(Object.entries(ANALYSIS) as [Analysis, string][]).map(([value, title]) => (
                  <button type="button" key={value} aria-current={module === value ? 'page' : undefined}
                          onClick={() => { navigate(value); toolsToggle.current?.focus() }}>
                    {title}
                  </button>
                ))}
              </div>
            </details>
          )}
          <button type="button" className="top-nav-item" aria-current={module === 'car' ? 'page' : undefined}
                  onClick={() => navigate('car')}>车端录包</button>
        </nav>
        <div className="header-actions">
          {runs.length > 0 && (
            <label className="run-picker">
              <span>当前录包</span>
              <select className="run-select" aria-label="切换录包" title={runs.find((run) => run.id === currentId)?.name} value={currentId} onChange={(event) => onSelect(event.target.value)}>
                {runs.map((run) => <option value={run.id} key={run.id}>{run.name}</option>)}
              </select>
              <Icon name="chevron" size={14} />
            </label>
          )}
          <button className="btn import-button" type="button" onClick={onImport}><Icon name="plus" />本地导入</button>
        </div>
      </div>
    </header>
  )
}
