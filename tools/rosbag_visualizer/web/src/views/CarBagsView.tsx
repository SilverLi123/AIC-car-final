import { useCallback, useEffect, useRef, useState } from 'react'
import { api } from '../api'
import { Icon } from '../components/Icon'
import type { CarBag, CarBagMode, JobStatus } from '../types'

const mapNames = { ring: '环岛', fork: '岔路', '': '未标注' }
const formatTime = new Intl.DateTimeFormat('zh-CN', {
  month: '2-digit', day: '2-digit', hour: '2-digit', minute: '2-digit',
  hour12: false, timeZone: 'Asia/Shanghai',
})

function formatSize(bytes: number) {
  return bytes >= 1024 ** 3 ? `${(bytes / 1024 ** 3).toFixed(2)} GiB` : `${Math.round(bytes / 1024 ** 2)} MiB`
}

function isActive(job: JobStatus | null) {
  return job?.status === 'queued' || job?.status === 'running'
}

function messageOf(error: unknown) {
  return error instanceof Error ? error.message : String(error)
}

export function CarBagsView({ active, onOpenRun }: {
  active: boolean
  onOpenRun: (id: string, mode: CarBagMode) => void
}) {
  const [catalog, setCatalog] = useState<{ host: string; bags: CarBag[] } | null>(null)
  const [scanning, setScanning] = useState(false)
  const [scanError, setScanError] = useState('')
  const [operationError, setOperationError] = useState('')
  const [map, setMap] = useState('all')
  const [query, setQuery] = useState('')
  const [selected, setSelected] = useState<{ bag: CarBag; mode: CarBagMode } | null>(null)
  const [job, setJob] = useState<JobStatus | null>(null)
  const [starting, setStarting] = useState(false)
  const requested = useRef(false)
  const busy = starting || isActive(job)

  const refresh = useCallback(async () => {
    setScanning(true)
    setScanError('')
    try {
      setCatalog(await api.carBags())
    } catch (error) {
      setScanError(messageOf(error))
    } finally {
      setScanning(false)
    }
  }, [])

  useEffect(() => {
    if (active && !requested.current) {
      requested.current = true
      void refresh()
    }
  }, [active, refresh])

  const jobId = isActive(job) ? job?.id : undefined
  const selectedRevision = selected?.bag.revision
  const selectedMode = selected?.mode
  useEffect(() => {
    if (!jobId) return
    let stopped = false
    let timer: number | undefined

    async function poll() {
      try {
        const status = await api.job(jobId!)
        if (stopped) return
        setJob(status)
        if (isActive(status)) {
          timer = window.setTimeout(poll, 650)
        } else if (status.runs[0]) {
          setCatalog((current) => current && {
            ...current,
            bags: current.bags.map((bag) => {
              if (bag.revision !== selectedRevision) return bag
              return selectedMode === 'telemetry'
                ? { ...bag, telemetry_downloaded: true, telemetry_run_id: status.runs[0] }
                : { ...bag, downloaded: true, run_id: status.runs[0] }
            }),
          })
        }
      } catch (error) {
        if (stopped) return
        setOperationError(`${messageOf(error)}。可重新点击录包以恢复查看任务。`)
        setJob(null)
      }
    }

    void poll()
    return () => {
      stopped = true
      window.clearTimeout(timer)
    }
  }, [jobId, selectedRevision, selectedMode])

  async function start(bag: CarBag, mode: CarBagMode) {
    const runId = mode === 'telemetry' ? bag.telemetry_run_id : bag.run_id
    if (runId) {
      onOpenRun(runId, mode)
      return
    }
    setOperationError('')
    setJob(null)
    setSelected({ bag, mode })
    setStarting(true)
    try {
      const result = await api.importCarBag(bag, mode)
      if ('run_id' in result) {
        onOpenRun(result.run_id, mode)
        return
      }
      setJob({ id: result.job_id, status: 'queued', message: '等待传输', progress: 0, runs: [], errors: [] })
    } catch (error) {
      setOperationError(messageOf(error))
    } finally {
      setStarting(false)
    }
  }

  if (!active) return null

  const search = query.trim().toLowerCase()
  const bags = catalog?.bags.filter((bag) => (map === 'all' || map === bag.map) &&
    `${bag.tag} ${bag.name}`.toLowerCase().includes(search)) ?? []
  const importedId = job?.runs[0]

  return (
    <main className="car-library review-wrap">
      <div className="car-library-head">
        <div className="review-intro">
          <h1>车端录包</h1>
          <p className="car-description">快速分析拉取遥测和日志。需要看相机画面时，拉取完整录包。</p>
        </div>
        <div className="car-connection">
          <span role="status">{scanning ? '正在连接小车…' : scanError ? '连接失败' : catalog?.host}</span>
          <button className="btn" type="button" onClick={refresh} disabled={scanning}>刷新列表</button>
        </div>
      </div>

      {scanError && <p className="car-notice" role="alert">{scanError}</p>}
      {operationError && <p className="car-notice" role="alert">{operationError}</p>}
      {(starting || job) && <section className="car-transfer" aria-label="录包拉取进度">
        <div className="car-transfer-head">
          <div>
            <strong>{selected?.bag.tag}</strong>
            <div role="status">{starting ? '正在提交…' : job?.message}</div>
          </div>
          {importedId && selectedMode && <button className="btn primary" type="button" onClick={() => onOpenRun(importedId, selectedMode)}>
            {selectedMode === 'telemetry' ? '打开分析' : '打开回放'} <Icon name="arrow" />
          </button>}
        </div>
        {busy && <progress max={1} value={job?.progress ?? 0} aria-label="录包传输及分析进度" />}
        {job?.errors.map((item) => <p className="error-text" role="alert" key={item.path}>{item.error}</p>)}
      </section>}

      {catalog && <>
        <div className="car-filters">
          <label>
            <span className="sr-only">搜索车端录包</span>
            <input className="input" type="search" placeholder="搜索录包名称" value={query} onChange={(event) => setQuery(event.target.value)} />
          </label>
          <label>
            <span className="sr-only">筛选赛道</span>
            <select className="input" value={map} onChange={(event) => setMap(event.target.value)}>
              <option value="all">全部赛道</option>
              <option value="ring">环岛</option>
              <option value="fork">岔路</option>
            </select>
          </label>
          <span className="car-count">{bags.length} 份录包</span>
        </div>
        {bags.length ? (
          <ul className="car-recordings" aria-label="已录制完成的录包">
            {bags.map((bag) => {
              const pulling = busy && bag.revision === selectedRevision
              return (
                <li className="car-recording" key={bag.name}>
                  <div className="car-recording-info">
                    <strong title={bag.name}>{bag.tag}</strong>
                    <div className="car-recording-meta">
                      <span className="car-map" data-map={bag.map}>{mapNames[bag.map]}</span>
                      <time dateTime={bag.recorded_at}>{formatTime.format(new Date(bag.recorded_at))}</time>
                      {bag.duration !== null && <span>{Math.round(bag.duration)} 秒</span>}
                      <span>{formatSize(bag.size_bytes)}</span>
                      <span>{bag.has_params ? '含运行参数' : '无可核对参数'}</span>
                    </div>
                  </div>
                  <div className="car-recording-actions">
                    {bag.supports_telemetry && (
                      <button className="btn car-pull" type="button" disabled={busy && !bag.telemetry_run_id}
                              onClick={() => void start(bag, 'telemetry')}>
                        {pulling && selectedMode === 'telemetry' ? '处理中…' : bag.telemetry_run_id ? '打开分析' : '快速分析'}
                      </button>
                    )}
                    <button className="btn" type="button" disabled={busy && !bag.run_id} onClick={() => void start(bag, 'full')}>
                      {pulling && selectedMode === 'full' ? '处理中…' : bag.run_id ? '打开回放' : bag.downloaded ? '导入本地副本' : '拉取完整包'}
                    </button>
                  </div>
                </li>
              )
            })}
          </ul>
        ) : <p className="car-notice">{catalog.bags.length ? '没有符合筛选条件的录包。' : '小车上暂时没有录制完成的录包。'}</p>}
      </>}
    </main>
  )
}
