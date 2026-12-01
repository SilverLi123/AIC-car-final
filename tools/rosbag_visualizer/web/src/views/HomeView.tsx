import { useEffect, useRef, useState } from 'react'
import { api } from '../api'
import { Icon } from '../components/Icon'
import { TimelineDock } from '../components/TimelineDock'
import { usePlayback } from '../lib/playback'
import { ANALYSIS, type ReviewEvent, type Analysis } from '../lib/reviewEvents'
import { fmtClock, fmtMetric, latestPoint } from '../lib/utils'
import type { RunBundle } from '../types'

function ReplayImage({ bundle }: { bundle: RunBundle }) {
  const player = usePlayback()
  const [mode, setMode] = useState<'raw' | 'overlay'>('raw')
  const [failedSrc, setFailedSrc] = useState('')
  const dialog = useRef<HTMLDialogElement>(null)
  const frameCount = bundle.frames.length
  const src = frameCount ? api.frameUrl(bundle.id, player.frameIndex, mode) : ''
  const alt = mode === 'raw' ? '车载相机画面' : '带离线巡线标记的车载画面'
  const empty = bundle.capture === 'telemetry' ? '遥测副本未包含画面。可在车端录包页拉取完整包。' : '这份录包没有相机画面。'

  useEffect(() => {
    if (!frameCount) return
    const neighbors = [player.frameIndex + 1, player.frameIndex + 2, player.frameIndex - 1]
    const prefetch = neighbors.filter((i) => i >= 0 && i < frameCount).map((i) => {
      const image = new Image()
      image.src = api.frameUrl(bundle.id, i, mode)
      return image
    })
    return () => { prefetch.length = 0 }
  }, [bundle.id, frameCount, mode, player.frameIndex])

  return (
    <section className="review-image" aria-labelledby="camera-title">
      <div className="review-image-toolbar">
        <h2 id="camera-title"><Icon name="camera" size={17} />车载画面</h2>
        {!!frameCount && (
          <div className="review-image-actions">
            <div className="view-toggle" role="group" aria-label="画面类型">
              <button type="button" aria-pressed={mode === 'raw'} onClick={() => setMode('raw')}>原始画面</button>
              <button type="button" aria-pressed={mode === 'overlay'} onClick={() => setMode('overlay')}>巡线叠加</button>
            </div>
            <button type="button" className="icon-button" aria-label="放大画面" title="放大画面"
                    disabled={failedSrc === src} onClick={() => dialog.current?.showModal()}>
              <Icon name="expand" size={17} />
            </button>
          </div>
        )}
      </div>
      <figure className="camera-figure">
        <div className="camera-stage">
          {src && src !== failedSrc
            ? <img src={src} alt={alt} onError={() => setFailedSrc(src)} />
            : <div className="camera-empty"><Icon name="camera" size={25} />{src ? '该帧读取失败，可切换时刻重试。' : empty}</div>}
        </div>
        {!!frameCount && (
          <figcaption><span>{mode === 'raw' ? '相机原图' : '离线重建'}</span>
            <span className="frame-number">第 {player.frameIndex + 1} / {frameCount} 帧</span>
          </figcaption>
        )}
      </figure>
      <dialog className="camera-dialog" ref={dialog} aria-label="放大的车载画面">
        <div className="camera-dialog-bar">
          <span>{alt} · {fmtClock(player.t)}</span>
          <form method="dialog"><button type="submit" className="btn">关闭</button></form>
        </div>
        {src && <img src={src} alt={alt} />}
      </dialog>
    </section>
  )
}

function VehicleStatus({ bundle }: { bundle: RunBundle }) {
  const { t } = usePlayback()
  const speed = latestPoint(bundle.series.odom_v?.points, t)
  const state = String(latestPoint(bundle.series.state?.points, t)?.[1] ?? '')
  const firstStart = bundle.events.find((event) => event.kind === 'start')
  const status = firstStart && t < firstStart.t ? { label: '等待启动', tone: 'neutral' }
    : state === 'tracking' ? { label: '正常巡线', tone: 'good' }
    : state === 'lost' ? { label: '丢线', tone: 'critical' }
    : state === 'yellow_line_detected' ? { label: '黄线停车', tone: 'warning' }
    : { label: '暂无状态记录', tone: 'neutral' }

  return (
    <section className="vehicle-status" aria-labelledby="vehicle-title">
      <h2 id="vehicle-title">当前车况</h2>
      <div className="vehicle-state" data-tone={status.tone}>
        <span className="review-dot" />{status.label}
      </div>
      <dl className="review-metrics">
        <div><dt>当前速度</dt><dd>{fmtMetric(speed?.[1], 2)}{speed && <small>m/s</small>}</dd></div>
        <div><dt>全程里程</dt><dd>{fmtMetric(bundle.summary.distance_m, 2)}{bundle.summary.distance_m != null && <small>m</small>}</dd></div>
      </dl>
    </section>
  )
}

export function HomeView({ bundle, events, featured, selected, onEvent, onAnalysis }: {
  bundle: RunBundle
  events: ReviewEvent[]
  featured: ReviewEvent[]
  selected: ReviewEvent | undefined
  onEvent: (event: ReviewEvent) => void
  onAnalysis: (module: Analysis) => void
}) {
  const [showAll, setShowAll] = useState(false)
  const markers = selected && !featured.includes(selected) ? [...featured, selected] : featured
  const visible = showAll ? events : markers
  const anomalies = bundle.anomalies.length
  const mapName = bundle.map === 'ring' ? '环岛赛道' : bundle.map === 'fork' ? '岔路赛道' : bundle.map

  return (
    <main className="review-page">
      <div className="review-wrap">
        <header className="review-intro">
          <h1>录包回放</h1>
          <div className="review-context">
            <span>{bundle.source === 'synthetic' ? '合成示例' : '实车记录'}</span>
            {mapName && <span>{mapName}</span>}
            <span>{bundle.summary.completed ? '终点已确认' : '终点未确认'}</span>
          </div>
        </header>
        <div className="review-grid">
          <ReplayImage bundle={bundle} />
          <aside className="review-notes" aria-label="车辆状态与事件">
            <VehicleStatus bundle={bundle} />
            <section className="key-events" aria-labelledby="events-title">
              <div className="events-heading">
                <h2 id="events-title">关键事件</h2>
                <span className={anomalies ? 'event-count has-anomalies' : 'event-count'}>
                  {anomalies ? `${anomalies} 条异常` : '未检出异常'}
                </span>
              </div>
              {visible.length ? (
                <ul className="review-event-list" data-expanded={showAll}>
                  {visible.map((event) => (
                    <li key={event.id}>
                      <button type="button" className="review-event" data-tone={event.tone}
                              aria-pressed={selected?.id === event.id} onClick={() => onEvent(event)}>
                        <span className="review-dot" />
                        <span className="review-event-title">{event.title}</span>
                        <span className="review-event-time">{fmtClock(event.time)}</span>
                        <Icon name="arrow" size={15} />
                      </button>
                    </li>
                  ))}
                </ul>
              ) : <p className="no-events">这份录包暂无可定位的关键事件。</p>}
              {events.length > featured.length && (
                <button type="button" className="text-button show-events" aria-expanded={showAll} onClick={() => setShowAll(!showAll)}>
                  {showAll ? '收起事件' : `展开全部 ${events.length} 条关键事件`}<Icon name="chevron" size={14} />
                </button>
              )}
              {selected && (
                <section className="review-evidence" aria-label="所选事件的依据">
                  <div className="evidence-meta">
                    <span>{selected.source}</span><time>{fmtClock(selected.time)}</time>
                  </div>
                  <h3>{selected.title}</h3>
                  {selected.description && <p>{selected.description}</p>}
                  {selected.anomaly && (
                    <details className="evidence-details">
                      <summary>详细依据</summary>
                      <p>{selected.anomaly.description}</p>
                      <p>{selected.anomaly.recommendation}</p>
                    </details>
                  )}
                  <button type="button" className="text-button" title={ANALYSIS[selected.module]}
                          onClick={() => { onEvent(selected); onAnalysis(selected.module) }}>
                    {selected.anomaly ? '查看原因' : '查看相关分析'}<Icon name="arrow" size={16} />
                  </button>
                </section>
              )}
            </section>
          </aside>
          <TimelineDock bundle={bundle} markers={markers} selectedId={selected?.id ?? null} onEvent={onEvent} />
        </div>
      </div>
    </main>
  )
}
