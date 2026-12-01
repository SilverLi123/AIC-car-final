import type { ReactNode } from 'react'
import type { Availability } from '../types'
import { sourceLabel } from '../lib/utils'

export function Panel({ title, subtitle, actions, children, className = '' }: {
  title?: string
  subtitle?: string
  actions?: ReactNode
  children: ReactNode
  className?: string
}) {
  return (
    <section className={`panel ${className}`}>
      {(title || actions) && (
        <header className="panel-head">
          {title && <span className="panel-title">{title}</span>}
          {subtitle && <span className="panel-sub">{subtitle}</span>}
          {actions && <div className="panel-actions">{actions}</div>}
        </header>
      )}
      {children}
    </section>
  )
}

export function Metric({ label, value, unit, tone }: { label: string; value: ReactNode; unit?: string; tone?: string }) {
  return (
    <div className="metric-box">
      <div className="m-label">{label}</div>
      <div className="m-value" style={tone ? { color: tone } : undefined}>
        {value}{unit && <small>{unit}</small>}
      </div>
    </div>
  )
}

export function SourceTag({ source, note }: { source: string; note?: string }) {
  const cls = source === 'recorded' ? 'confirmed' : source === 'inferred' ? 'inferred' : source === 'unavailable' ? 'unavailable' : (source === 'synthetic' ? 'synthetic' : '')
  return <span className={`tag ${cls}`} title={note || ''}>{sourceLabel(source)}</span>
}

export function AvailabilityGrid({ availability }: { availability: Record<string, Availability> }) {
  const tone = (state: string) => state === 'recorded' ? 'var(--green)' : state === 'reconstructed' ? 'var(--blue)' : state === 'inferred' ? 'var(--accent)' : state === 'default' ? '#a58cff' : '#3a424f'
  return (
    <div className="availability">
      {Object.entries(availability).map(([name, item]) => (
        <div className="avail-row" key={name} title={item.note || item.source}>
          <span className="name">{name}</span>
          <span className="bar"><span style={{ width: item.state === 'unavailable' ? '8%' : '100%', background: tone(item.state) }} /></span>
          <span style={{ width: 42, textAlign: 'right' }}>{item.state === 'unavailable' ? '缺失' : item.state === 'recorded' ? '实车' : item.state === 'reconstructed' ? '重建' : item.state === 'default' ? '默认' : '推断'}</span>
        </div>
      ))}
    </div>
  )
}

export function Empty({ children }: { children: ReactNode }) {
  return <div className="empty-state">{children}</div>
}

export function InfoNote({ children }: { children: ReactNode }) {
  return <div className="notice">{children}</div>
}

export function Spinner({ label = '加载中…' }: { label?: string }) {
  return <div className="center-screen"><div className="spin" style={{ width: 22, height: 22, border: '2px solid #353946', borderTopColor: 'var(--accent)', borderRadius: '50%', animation: 'spin .8s linear infinite' }} /><span>{label}</span><style>{'@keyframes spin{to{transform:rotate(360deg)}}'}</style></div>
}
