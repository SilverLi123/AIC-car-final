import { useEffect, useMemo, useState } from 'react'
import { api } from '../api'
import { Empty, Panel, SourceTag } from '../components/UI'
import type { LogRow, RunBundle } from '../types'
import { sourceLabel } from '../lib/utils'

export function DataView({ bundle }: { bundle: RunBundle }) {
  const nodes = Object.keys(bundle.params || {})
  const [node, setNode] = useState(nodes[0] || '')
  const [query, setQuery] = useState('')
  const [logs, setLogs] = useState<LogRow[]>([])
  const [level, setLevel] = useState('info')
  useEffect(() => { api.logs(bundle.id).then((data) => setLogs(data.logs)) }, [bundle.id])
  const rows = useMemo(() => {
    const values = bundle.params[node] || {}
    return Object.entries(values).filter(([key]) => key.toLowerCase().includes(query.toLowerCase()))
  }, [bundle.params, node, query])
  const filteredLogs = logs.filter((row) => row.level >= ({ debug: 10, info: 20, warn: 30, error: 40 }[level] || 0))
  return (
    <div className="view-scroll">
      <div className="view-pad stack">
        <div className="section-title-row">
          <h2>数据与参数</h2>
          <span className="desc">话题覆盖、参数快照、日志与来源口径</span>
          <span style={{ marginLeft: 'auto', display: 'flex', gap: 6 }}>
            <a className="btn small" href={`/api/runs/${bundle.id}/export/frames.csv`}>逐帧 CSV</a>
            <a className="btn small" href={`/api/runs/${bundle.id}/export/speed.csv`}>速度 CSV</a>
            <a className="btn small" href={`/api/runs/${bundle.id}/export/events.csv`}>事件 CSV</a>
            <SourceTag source={bundle.source === 'synthetic' ? 'synthetic' : 'recorded'} />
          </span>
        </div>
        <div className="grid-2">
          <Panel title="话题清单" subtitle={`${bundle.topic_count} 个话题 · ${bundle.message_count}条消息`}>
            <div className="panel-body" style={{ padding: 0, maxHeight: 360, overflow: 'auto' }}>
              <table className="table">
                <thead><tr><th>话题</th><th>类型</th><th>条数</th><th>频率</th><th>状态</th></tr></thead>
                <tbody>
                  {bundle.topics.map((topic) => (
                    <tr key={topic.name}>
                      <td className="mono">{topic.name}</td>
                      <td className="mono" style={{ fontSize: 9.5 }}>{topic.type}</td>
                      <td className="mono">{topic.count}</td>
                      <td className="mono">{topic.fps?.toFixed(1)}</td>
                      <td><span style={{ color: topic.status === 'ok' ? 'var(--green)' : topic.status === 'empty' ? 'var(--dim)' : 'var(--red)' }}>{topic.status}</span>{topic.decode_errors > 0 && <span className="mono" style={{ color: 'var(--red)' }}> · {topic.decode_errors} err</span>}</td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>
          </Panel>
          <Panel title="数据可用性" subtitle="传感器与控制记录的覆盖情况">
            <div className="panel-body" style={{ maxHeight: 360, overflow: 'auto' }}>
              <table className="table">
                <thead><tr><th>通道</th><th>状态</th><th>来源</th><th>说明</th></tr></thead>
                <tbody>
                  {Object.entries(bundle.availability).map(([name, item]) => (
                    <tr key={name}>
                      <td className="mono">{name}</td>
                      <td><span className={`tag ${item.state === 'recorded' ? 'confirmed' : item.state === 'inferred' ? 'inferred' : item.state === 'unavailable' ? 'unavailable' : ''}`}>{sourceLabel(item.state)}</span></td>
                      <td className="mono" style={{ fontSize: 9.5 }}>{item.source}</td>
                      <td style={{ fontSize: 10 }}>{item.note}</td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>
          </Panel>
        </div>
        <details className="analysis-disclosure">
          <summary>参数快照</summary>
          <p className="parameter-source">{bundle.params_file || '暂无随包参数文件'}</p>
          <Panel title="搜索参数" actions={
            <div style={{ display: 'flex', gap: 6 }}>
              <select className="compare-select" aria-label="参数节点" value={node} onChange={(event) => setNode(event.target.value)}>
                {nodes.map((name) => <option key={name} value={name}>{name}</option>)}
              </select>
              <input className="compare-select" aria-label="搜索参数" placeholder="搜索参数" value={query} onChange={(event) => setQuery(event.target.value)} />
            </div>
          }>
            <div className="panel-body" style={{ padding: 0, maxHeight: 380, overflow: 'auto' }}>
              {rows.length === 0 ? <Empty>无参数或参数文件不可用。</Empty> : (
                <table className="table">
                  <thead><tr><th>参数</th><th>值</th></tr></thead>
                  <tbody>{rows.map(([key, value]) => <tr key={key}><td className="mono">{key}</td><td className="mono">{typeof value === 'object' ? JSON.stringify(value) : String(value)}</td></tr>)}</tbody>
                </table>
              )}
            </div>
          </Panel>
        </details>
        <Panel title="ROS 日志" subtitle={`${logs.length} 条`} actions={
          <select className="compare-select" value={level} onChange={(event) => setLevel(event.target.value)}>
            <option value="debug">DEBUG</option><option value="info">INFO</option><option value="warn">WARN</option><option value="error">ERROR</option>
          </select>
        }>
          <div className="panel-body" style={{ padding: 0, maxHeight: 320, overflow: 'auto' }}>
            {filteredLogs.length === 0 ? <Empty>无日志记录（/rosout 缺失）。</Empty> : (
              <table className="table">
                <thead><tr><th>t</th><th>level</th><th>logger</th><th>message</th></tr></thead>
                <tbody>{filteredLogs.slice(-400).map((row, index) => (
                  <tr key={index}><td className="mono">{row.t.toFixed(2)}</td><td className="mono">{row.level}</td><td className="mono" style={{ fontSize: 9.5 }}>{row.name}</td><td style={{ fontSize: 10 }}>{row.text}</td></tr>
                ))}</tbody>
              </table>
            )}
          </div>
        </Panel>
        <Panel title="已知限制">
          <div className="panel-body"><ul className="limitation-list">{bundle.limitations.map((item) => <li key={item}>{item}</li>)}</ul></div>
        </Panel>
      </div>
    </div>
  )
}
