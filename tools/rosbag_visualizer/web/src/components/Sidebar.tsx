import type { Anomaly, RunBundle } from '../types'
import { fmtClock, severityTone } from '../lib/utils'


export const MODULES = [
  { id: 'overview', code: 'OV', label: '总览 / 回放' },
  { id: 'vision', code: 'VI', label: 'Vision 视觉处理' },
  { id: 'motion', code: 'MO', label: 'Motion 运动控制' },
  { id: 'yolo', code: 'YO', label: 'YOLO 数字决策' },
  { id: 'avoid', code: 'AV', label: 'Avoidance 红障避让' },
  { id: 'state', code: 'ST', label: 'State 状态机' },
  { id: 'trajectory', code: 'TR', label: 'Trajectory 轨迹' },
  { id: 'compare', code: 'CP', label: 'Baseline / 对比' },
  { id: 'data', code: 'DA', label: '数据与参数' },
]

export function Sidebar({ bundle, module, onModule, activeAnomaly, onAnomaly }: {
  bundle: RunBundle
  module: string
  onModule: (id: string) => void
  activeAnomaly: string | null
  onAnomaly: (anomaly: Anomaly) => void
}) {
  return (
    <aside className="sidebar">
      <div className="side-section" style={{ paddingBottom: 8 }}>
        <button className="back-home" onClick={() => onModule('home')}>← 工作台</button>
      </div>
      <div className="side-section">
        <div className="side-title"><span>模块</span><span>{MODULES.length}</span></div>
        <nav className="nav-list">
          {MODULES.map((item) => (
            <button key={item.id} className={`nav-item ${module === item.id ? 'active' : ''}`} onClick={() => onModule(item.id)}>
              <span className="nav-code">{item.code}</span>
              <span>{item.label}</span>
              {item.id === 'compare' && <span className="nav-badge">±</span>}
            </button>
          ))}
        </nav>
      </div>
      <div className="side-section grow">
        <div className="side-title"><span>异常事件</span><span>{bundle.anomalies.length}</span></div>
        <div className="anomaly-scroll">
          {bundle.anomalies.length === 0 && (
            <div style={{ color: '#676977', fontSize: 10.5, lineHeight: 1.6, padding: '4px 2px' }}>
              未检出配置规则内的异常。规则阈值可在 studio/rules.yaml 调整。
            </div>
          )}
          {bundle.anomalies.map((anomaly) => (
            <div
              key={anomaly.id}
              className="anomaly"
              style={activeAnomaly === anomaly.id ? { borderColor: 'rgba(229,181,104,.5)', background: 'rgba(229,181,104,.06)' } : undefined}
              onClick={() => onAnomaly(anomaly)}
              title={anomaly.description}
            >
              <div className="an-title">
                <span className="dot" style={{ background: severityTone(anomaly.severity) }} />
                <span>{anomaly.title}</span>
              </div>
              <div className="an-desc">{anomaly.description}</div>
              <div className="an-meta">
                <span>{fmtClock(anomaly.t_start)}</span>
                <span>{anomaly.duration.toFixed(2)}s</span>
                <span className={`tag ${anomaly.evidence_class === 'confirmed' ? 'confirmed' : 'inferred'}`}>
                  {anomaly.evidence_class === 'confirmed' ? '确认' : '推断'}
                </span>
              </div>
            </div>
          ))}
        </div>
      </div>
      <div className="side-section" style={{ borderTop: '1px solid var(--line-soft)', borderBottom: 0 }}>
        <div className="side-title"><span>数据完整性</span><span>{Object.values(bundle.availability).filter((a) => a.state !== 'unavailable').length}/{Object.keys(bundle.availability).length}</span></div>
        <div style={{ display: 'flex', flexWrap: 'wrap', gap: 3 }}>
          {Object.entries(bundle.availability).map(([name, item]) => {
            const tone = item.state === 'recorded' ? '#b8e986' : item.state === 'reconstructed' ? '#79dfff' : item.state === 'inferred' ? '#d7ff65' : item.state === 'default' ? '#a58cff' : '#343b46'
            return <span key={name} title={`${name}: ${item.state} — ${item.note || ''}`} style={{ width: 9, height: 9, borderRadius: 2, background: tone, opacity: item.state === 'unavailable' ? 0.45 : 0.9 }} />
          })}
        </div>
      </div>
    </aside>
  )
}
