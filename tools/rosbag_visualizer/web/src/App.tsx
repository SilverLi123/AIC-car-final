import { useEffect, useMemo, useState } from 'react'
import { api } from './api'
import { Header } from './components/Header'
import { Icon } from './components/Icon'
import { ImportModal } from './components/ImportModal'
import { PlaybackProvider, usePlayback } from './lib/playback'
import { ANALYSIS, buildReviewEvents, type ReviewEvent, type StudioView } from './lib/reviewEvents'
import { RightRail } from './components/RightRail'
import { TimelineDock } from './components/TimelineDock'
import { VisionPanel } from './components/VisionPanel'
import { Spinner } from './components/UI'
import type { RunBundle, RunSummary } from './types'
import { MotionView } from './views/MotionView'
import { VisionView } from './views/VisionView'
import { YoloView } from './views/YoloView'
import { AvoidView } from './views/AvoidView'
import { StateView } from './views/StateView'
import { TrajectoryView } from './views/TrajectoryView'
import { CompareView } from './views/CompareView'
import { DataView } from './views/DataView'
import { HomeView } from './views/HomeView'
import { CarBagsView } from './views/CarBagsView'

function CameraAnalysis({ bundle, module }: { bundle: RunBundle; module: 'vision' | 'overview' }) {
  const [telemetryOpen, setTelemetryOpen] = useState(false)

  return (
    <div className="camera-analysis">
      <div className="camera-analysis-header">
        <h2>{ANALYSIS[module]}</h2>
        <button className="quiet-button" type="button" aria-expanded={telemetryOpen} onClick={() => setTelemetryOpen(!telemetryOpen)}>
          帧内遥测<Icon name="chevron" size={14} />
        </button>
      </div>
      <div className="camera-analysis-content">
        {module === 'overview' ? <VisionPanel bundle={bundle} /> : <VisionView bundle={bundle} />}
        {telemetryOpen && <RightRail bundle={bundle} />}
      </div>
    </div>
  )
}

function StudioBody({ bundle, runs, module, setModule }: {
  bundle: RunBundle
  runs: RunSummary[]
  module: Exclude<StudioView, 'car'>
  setModule: (value: StudioView) => void
}) {
  const player = usePlayback()
  const [selectedId, setSelectedId] = useState<string | null>(null)
  const { ordered, featured } = useMemo(() => buildReviewEvents(bundle), [bundle])
  const selected = ordered.find((event) => event.id === selectedId)

  function selectEvent(event: ReviewEvent) {
    setSelectedId(event.id)
    player.seekEvent(event.time)
  }

  if (module === 'home') {
    return <HomeView bundle={bundle} events={ordered} featured={featured} selected={selected}
                     onEvent={selectEvent} onAnalysis={setModule} />
  }

  const content = (() => {
    if (module === 'overview' || module === 'vision') return <CameraAnalysis key={module} bundle={bundle} module={module} />
    if (module === 'motion') return <MotionView bundle={bundle} />
    if (module === 'yolo') return <YoloView bundle={bundle} />
    if (module === 'avoid') return <AvoidView bundle={bundle} />
    if (module === 'state') return <StateView bundle={bundle} activeAnomaly={selected?.anomaly?.id ?? null} />
    if (module === 'trajectory') return <TrajectoryView bundle={bundle} />
    if (module === 'compare') return <CompareView bundle={bundle} runs={runs} />
    return <DataView bundle={bundle} />
  })()
  const markers = selected && !featured.includes(selected) ? [...featured, selected] : featured

  return (
    <main className="analysis-page">
      <div className="analysis-workarea">{content}</div>
      <TimelineDock bundle={bundle} markers={markers} selectedId={selectedId} onEvent={selectEvent} />
    </main>
  )
}

export default function App() {
  const [runs, setRuns] = useState<RunSummary[]>([])
  const [currentId, setCurrentId] = useState('')
  const [bundle, setBundle] = useState<RunBundle | null>(null)
  const [loading, setLoading] = useState(true)
  const [error, setError] = useState('')
  const [importOpen, setImportOpen] = useState(false)
  const [module, setModule] = useState<StudioView>('home')

  async function refreshRuns(importedId?: string) {
    setLoading(true)
    setError('')
    try {
      const { runs: updated } = await api.runs()
      setRuns(updated)
      const fallback = updated.find((run) => run.source === 'recorded')
        ?? updated.find((run) => run.name === 'demo_ring_baseline')
        ?? updated[0]
      const nextId = updated.find((run) => run.id === importedId)?.id ?? fallback?.id ?? ''
      if (nextId === currentId) setLoading(false)
      setCurrentId(nextId)
      if (!nextId) setBundle(null)
    } catch (err) {
      setError(String(err))
      setLoading(false)
    }
  }

  useEffect(() => { void refreshRuns() }, [])
  useEffect(() => { window.scrollTo(0, 0) }, [module, currentId])

  useEffect(() => {
    if (!currentId) return
    let cancelled = false
    setLoading(true)
    setError('')
    api.run(currentId).then((data) => {
      if (cancelled) return
      setBundle(data)
      setLoading(false)
    }).catch((err) => {
      if (cancelled) return
      setError(String(err))
      setLoading(false)
    })
    return () => { cancelled = true }
  }, [currentId])

  const ready = !loading && !error && bundle?.id === currentId
  const carView = module === 'car'

  return (
    <div className="app">
      <Header runs={runs} currentId={currentId} module={module} hasRun={ready}
              onSelect={(id) => { setModule('home'); setCurrentId(id) }}
              onImport={() => setImportOpen(true)} onNavigate={setModule} />
      <CarBagsView active={carView} onOpenRun={(id, mode) => {
        setModule(mode === 'telemetry' ? 'motion' : 'home')
        void refreshRuns(id)
      }} />
      {!carView && loading && <Spinner label="正在加载录包…" />}
      {!carView && !loading && error && (
        <main className="center-screen">
          <h1>无法加载录包</h1>
          <p className="error-text">{error}</p>
          <button className="btn" onClick={() => window.location.reload()}>重新加载</button>
        </main>
      )}
      {!carView && !loading && !error && !bundle && (
        <main className="center-screen">
          <h1>还没有录包</h1>
          <p>从小车拉取一份录包，或导入电脑上的 ROS 2 录包。</p>
          <div className="empty-actions">
            <button className="btn primary" onClick={() => setModule('car')}>查看车端录包</button>
            <button className="btn" onClick={() => setImportOpen(true)}>本地导入</button>
          </div>
        </main>
      )}
      {ready && bundle && (
        <PlaybackProvider key={bundle.id} duration={bundle.duration} frames={bundle.frames} active={!carView}>
          {!carView && <StudioBody bundle={bundle} runs={runs} module={module} setModule={setModule} />}
        </PlaybackProvider>
      )}
      <ImportModal open={importOpen} onClose={() => setImportOpen(false)} onImported={(id) => { void refreshRuns(id) }} />
    </div>
  )
}
