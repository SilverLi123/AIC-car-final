import { useEffect, useRef, useState } from 'react'
import { api } from '../api'
import type { JobStatus } from '../types'

export function ImportModal({ open, onClose, onImported }: {
  open: boolean
  onClose: () => void
  onImported: (id: string) => void
}) {
  const dialog = useRef<HTMLDialogElement>(null)
  const [root, setRoot] = useState('data/rosbags_raw')
  const [bags, setBags] = useState<any[]>([])
  const [selected, setSelected] = useState<Record<string, boolean>>({})
  const [scanning, setScanning] = useState(false)
  const [job, setJob] = useState<JobStatus | null>(null)
  const [error, setError] = useState('')

  useEffect(() => {
    if (!open) {
      dialog.current?.close()
      setJob(null); setError(''); setBags([]); setSelected({})
      return
    }
    if (!dialog.current?.open) dialog.current?.showModal()
    api.config().then((config) => {
      if (root === 'data/rosbags_raw' && config.default_scan_roots.length) setRoot(config.default_scan_roots[0])
    }).catch(() => {})
  }, [open])

  const scan = async () => {
    setScanning(true); setError(''); setBags([])
    try {
      const result = await api.discover(root)
      setBags(result.bags)
      const next: Record<string, boolean> = {}
      for (const bag of result.bags) if (!bag.error && !bag.already_imported) next[bag.path] = true
      setSelected(next)
      if (!result.bags.length) setError('该路径下没有发现 .db3 / .mcap 录包。')
    } catch (err: any) {
      setError(String(err.message || err))
    } finally {
      setScanning(false)
    }
  }

  const startImport = async () => {
    const paths = Object.keys(selected).filter((key) => selected[key])
    if (!paths.length) { setError('请至少选择一个录包。'); return }
    try {
      const started = await api.importRuns(paths)
      setJob({ id: started.job_id, status: 'queued', message: '等待导入', progress: 0, runs: [], errors: [] })
      poll(started.job_id)
    } catch (err: any) {
      setError(String(err.message || err))
    }
  }

  const poll = (jobId: string) => {
    const timer = window.setInterval(async () => {
      try {
        const status = await api.job(jobId)
        setJob(status)
        if (['done', 'partial', 'failed'].includes(status.status)) {
          window.clearInterval(timer)
          if (status.runs.length) onImported(status.runs[0])
        }
      } catch (err: any) {
        window.clearInterval(timer)
        setError(String(err.message || err))
      }
    }, 700)
  }

  return (
    <dialog className="modal" ref={dialog} aria-labelledby="import-title"
            onCancel={(event) => { event.preventDefault(); onClose() }}
            onClick={(event) => { if (event.target === event.currentTarget) onClose() }}>
      <div className="modal-head">
        <h3 id="import-title">导入 ROS 2 录包</h3>
        <span className="tag">SQLite3 · MCAP · zstd · 分片</span>
        <button className="btn small" style={{ marginLeft: 'auto' }} onClick={onClose}>关闭</button>
      </div>
      <div className="modal-body">
        <div className="scan-row">
          <input className="input mono" value={root} onChange={(event) => setRoot(event.target.value)}
                 aria-label="录包目录" placeholder="录包目录或父目录" />
          <button className="btn" onClick={scan} disabled={scanning}>{scanning ? '扫描中…' : '扫描'}</button>
        </div>
        {bags.length > 0 && (
          <div style={{ margin: '10px 0' }}>
            {bags.map((bag) => (
              <label className="bag-option" key={bag.path}>
                <input type="checkbox" disabled={!!bag.error || bag.already_imported}
                       checked={!!selected[bag.path]}
                       onChange={(event) => setSelected({ ...selected, [bag.path]: event.target.checked })} />
                <div className="meta">
                  <div className="name">{bag.name || bag.path} {bag.already_imported && <span className="tag">已导入</span>}</div>
                  <div className="path">{bag.path}</div>
                </div>
                <span className="mono" style={{ fontSize: 10, color: 'var(--muted)' }}>{bag.size_mb ? `${bag.size_mb} MB` : ''}</span>
                <span className="tag">{bag.storage || '—'}</span>
                {bag.error && <span className="tag" style={{ color: 'var(--red)' }}>错误</span>}
              </label>
            ))}
          </div>
        )}
        {error && <div className="error-text">{error}</div>}
        {job && (
          <div style={{ marginTop: 12 }}>
            <div className="mono" style={{ fontSize: 10.5, color: 'var(--muted)' }}>{job.message}</div>
            <div className="progress"><span style={{ width: `${Math.round((job.progress || 0) * 100)}%` }} /></div>
            {job.errors.map((item) => <div className="error-text" key={item.path}>{item.path}: {item.error}</div>)}
          </div>
        )}
        <details className="import-help">
          <summary>如何生成示例录包？</summary>
          <p>在仓库根目录运行 <code>python tools/rosbag_visualizer/synthetic_studio.py</code>，
            再扫描 <code>tools/rosbag_visualizer/sample_data</code>。</p>
        </details>
      </div>
      <div className="modal-foot">
        <button className="btn" onClick={onClose}>取消</button>
        <button className="btn primary" onClick={startImport} disabled={!Object.values(selected).some(Boolean) || job?.status === 'queued' || job?.status === 'running'}>开始导入</button>
      </div>
    </dialog>
  )
}
