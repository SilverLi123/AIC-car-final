import { useCallback, useEffect, useState } from 'react'
import { api } from './api'
import { Header } from './components/Header'
import { ImportModal } from './components/ImportModal'
import { PlaybackProvider, usePlayback } from './lib/playback'
import { Sidebar } from './components/Sidebar'
import { RightRail } from './components/RightRail'
import { TimelineDock } from './components/TimelineDock'
import { VisionPanel } from './components/VisionPanel'
import { Spinner } from './components/UI'
import type { Anomaly, RunBundle, RunSummary } from './types'
import { MotionView } from './views/MotionView'
import { VisionView } from './views/VisionView'
import { YoloView } from './views/YoloView'
import { AvoidView } from './views/AvoidView'
import { StateView } from './views/StateView'
import { TrajectoryView } from './views/TrajectoryView'
import { CompareView } from './views/CompareView'
import { DataView } from './views/DataView'
import { HomeView } from './views/HomeView'

function StudioBody({ bundle, runs, module, setModule, activeAnomaly, setActiveAnomaly }: {
  bundle: RunBundle
  runs: RunSummary[]
  module: string
  setModule: (value: string) => void
  activeAnomaly: string | null
  setActiveAnomaly: (value: string | null) => void
}) {
  const player = usePlayback()

  const jumpAnomaly = (anomaly: Anomaly) => {
    setActiveAnomaly(anomaly.id)
    player.seekEvent(anomaly.jump_t)
    if (['cone_collision_risk', 'brake_abnormal'].includes(anomaly.rule)) setModule('avoid')
    else if (anomaly.rule === 'digit_decision') setModule('yolo')
    else if (['lost_line', 'steering_sway', 'mux_flap'].includes(anomaly.rule)) setModule('state')
    else if (['end_miss'].includes(anomaly.rule)) setModule('state')
    else if (['tjunction_miss'].includes(anomaly.rule)) setModule('state')
  }

  const content = (() => {
    if (module === 'home') return <HomeView bundle={bundle} onOpen={setModule} />
    if (module === 'overview') return <VisionPanel bundle={bundle} />
    if (module === 'vision') return <VisionView bundle={bundle} />
    if (module === 'motion') return <MotionView bundle={bundle} />
    if (module === 'yolo') return <YoloView bundle={bundle} />
    if (module === 'avoid') return <AvoidView bundle={bundle} />
    if (module === 'state') return <StateView bundle={bundle} activeAnomaly={activeAnomaly} />
    if (module === 'trajectory') return <TrajectoryView bundle={bundle} />
    if (module === 'compare') return <CompareView bundle={bundle} runs={runs} />
    return <DataView bundle={bundle} />
  })()

  if (module === 'home') return <HomeView bundle={bundle} onOpen={setModule} />

  const showRail = module === 'overview' || module === 'vision'
  return (
    <>
      <div className="main">
        <Sidebar bundle={bundle} module={module} onModule={setModule}
                 activeAnomaly={activeAnomaly} onAnomaly={jumpAnomaly} />
        <div className="workarea">{content}</div>
        {showRail && <RightRail bundle={bundle} />}
      </div>
      <TimelineDock bundle={bundle} />
    </>
  )
}

export default function App() {
  const [runs, setRuns] = useState<RunSummary[]>([])
  const [currentId, setCurrentId] = useState('')
  const [bundle, setBundle] = useState<RunBundle | null>(null)
  const [loading, setLoading] = useState(true)
  const [error, setError] = useState('')
  const [importOpen, setImportOpen] = useState(false)
  const [module, setModule] = useState('home')
  const [activeAnomaly, setActiveAnomaly] = useState<string | null>(null)

  const refreshRuns = useCallback(async (preferred?: string) => {
    const result = await api.runs()
    setRuns(result.runs)
    const fallback = result.runs.find((run) => run.name === 'demo_ring_baseline')
      || result.runs.find((run) => run.source === 'synthetic')
      || result.runs[0]
    const nextId = preferred || currentId || fallback?.id || ''
    if (nextId !== currentId) setCurrentId(nextId)
    if (!nextId) { setBundle(null); setLoading(false) }
    return { runs: result.runs, nextId }
  }, [currentId])

  useEffect(() => {
    refreshRuns().catch((err) => { setError(String(err)); setLoading(false) })
  }, [])

  useEffect(() => {
    setModule('home')
    setActiveAnomaly(null)
  }, [currentId])

  useEffect(() => {
    if (!currentId) return
    setLoading(true)
    api.run(currentId).then((data) => { setBundle(data); setLoading(false); setError('') })
      .catch((err) => { setError(String(err)); setLoading(false) })
  }, [currentId])

  const handleImported = () => {
    refreshRuns().then(({ runs: updated }) => { if (updated.length) setCurrentId(updated[0].id) })
  }

  const exportCsv = () => {
    if (bundle) window.open(`/api/runs/${bundle.id}/export/frames.csv`, '_blank')
  }

  return (
    <div className={`app ${module === 'home' && bundle ? 'app-home' : ''}`}>
      <Header runs={runs} currentId={currentId} bundle={bundle} onSelect={setCurrentId}
              onImport={() => setImportOpen(true)} onExport={exportCsv} onHome={() => setModule('home')} home={module === 'home'} />
      {loading && <div className="main"><Spinner label="正在加载录包分析…" /></div>}
      {!loading && error && <div className="main"><div className="center-screen" style={{ gridColumn: '1 / -1' }}><h1>加载失败</h1><p className="error-text">{error}</p></div></div>}
      {!loading && !error && !bundle && (
        <div className="main">
          <div className="center-screen" style={{ width: '100%' }}>
            <h1>AIC Debug Studio</h1>
            <p>离线机器人 Debug 工作台。导入 ROS 2 录包（SQLite3 / MCAP / 分片 / zstd），或先在仓库根目录生成合成示例录包。</p>
            <div style={{ display: 'flex', gap: 10 }}>
              <button className="btn primary" onClick={() => setImportOpen(true)}>导入录包</button>
              <button className="btn" onClick={() => refreshRuns()}>刷新</button>
            </div>
            <p style={{ fontSize: 11, color: '#676977' }}>
              生成示例：<code className="kbd">python3 tools/rosbag_visualizer/synthetic_studio.py</code>
            </p>
          </div>
        </div>
      )}
      {!loading && !error && bundle && (
        <PlaybackProvider key={bundle.id} duration={bundle.duration} frames={bundle.frames}>
          <StudioBody bundle={bundle} runs={runs} module={module} setModule={setModule}
                      activeAnomaly={activeAnomaly} setActiveAnomaly={setActiveAnomaly} />
        </PlaybackProvider>
      )}
      <ImportModal open={importOpen} onClose={() => setImportOpen(false)} onImported={handleImported} />
    </div>
  )
}
