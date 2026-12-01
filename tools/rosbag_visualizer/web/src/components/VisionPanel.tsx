import { useEffect, useRef, useState } from 'react'
import { api } from '../api'
import { usePlayback } from '../lib/playback'
import type { RunBundle } from '../types'

const VIEW_OPTIONS = [
  ['raw', '原图'], ['overlay', '重建叠加'], ['roi', 'ROI'], ['blur', '高斯模糊'],
  ['hsv', 'HSV'], ['road', '白路原始 Mask'], ['white', '形态学后 Mask'], ['yellow', '黄线 Mask'],
  ['red', '红障 Mask'], ['contours', '轮廓 / 目标'], ['bands', 'Near / Far'], ['debug', '录制调试图'],
  ['grid', '12 格全流程'],
] as const

export function VisionPanel({ bundle }: { bundle: RunBundle }) {
  const player = usePlayback()
  const [layout, setLayout] = useState<'single' | 'dual' | 'grid'>('single')
  const [leftMode, setLeftMode] = useState('raw')
  const [rightMode, setRightMode] = useState('overlay')
  const [zoomed, setZoomed] = useState(false)
  const prefetch = useRef<HTMLImageElement[]>([])
  useEffect(() => {
    if (!zoomed) return
    const handler = (event: KeyboardEvent) => { if (event.key === 'Escape') setZoomed(false) }
    window.addEventListener('keydown', handler)
    return () => window.removeEventListener('keydown', handler)
  }, [zoomed])
  const frames = bundle.frames
  const frame = player.frame
  const frameIndex = player.frameIndex

  useEffect(() => {
    if (!frames.length) return
    for (const offset of [1, 2, -1]) {
      const index = Math.max(0, Math.min(frames.length - 1, frameIndex + offset))
      const mode = layout === 'grid' ? 'raw' : leftMode
      const image = new Image()
      image.src = api.frameUrl(bundle.id, index, mode)
      prefetch.current.push(image)
    }
    return () => { prefetch.current = [] }
  }, [bundle.id, frameIndex, frames.length, leftMode, layout])

  if (!frames.length) {
    return (
      <div className="vision-panel">
        <div className="vision-toolbar"><span className="panel-title">视觉回放</span></div>
        <div className="vision-stage"><div className="vision-empty">该录包没有图像话题，视觉回放不可用。</div></div>
      </div>
    )
  }

  const currentMode = layout === 'grid' ? 'grid' : leftMode
  const mainUrl = api.frameUrl(bundle.id, frameIndex, currentMode)
  const debugAvailable = bundle.topics.some((topic) => topic.name === '/line_follower/debug_image')

  return (
    <div className="vision-panel">
      <div className="vision-toolbar">
        <div className="seg">
          <button className={layout === 'single' ? 'active' : ''} onClick={() => setLayout('single')}>单画面</button>
          <button className={layout === 'dual' ? 'active' : ''} onClick={() => setLayout('dual')}>双画面对比</button>
          <button className={layout === 'grid' ? 'active' : ''} onClick={() => setLayout('grid')}>完整多格</button>
        </div>
        {layout !== 'grid' && (
          <select className="compare-select" value={leftMode} onChange={(event) => setLeftMode(event.target.value)}>
            {VIEW_OPTIONS.filter(([value]) => value !== 'grid' && (value !== 'debug' || debugAvailable)).map(([value, label]) => (
              <option key={value} value={value}>{label}</option>
            ))}
          </select>
        )}
        {layout === 'dual' && (
          <select className="compare-select" value={rightMode} onChange={(event) => setRightMode(event.target.value)}>
            {VIEW_OPTIONS.filter(([value]) => value !== 'grid' && (value !== 'debug' || debugAvailable)).map(([value, label]) => (
              <option key={value} value={value}>{label}</option>
            ))}
          </select>
        )}
        <span className="vision-frame-count">FRAME {String(frameIndex + 1).padStart(4, '0')} / {frames.length}</span>
        <div className="spacer" />
        <div className="mask-legend">
          <span>源 {bundle.frame_source || '—'}</span>
          <span>参数 {bundle.params_source === 'recorded' ? '随包快照' : '默认值'}</span>
          <span>重建视觉</span>
        </div>
        <button className="btn small" onClick={() => setZoomed(true)}>放大</button>
      </div>
      <div className="vision-stage">
        {layout === 'single' && (
          <div className="vision-frame-wrap">
            <img src={mainUrl} alt="vision frame" onClick={() => setZoomed(true)} />
          </div>
        )}
        {layout === 'dual' && (
          <div className="vision-dual">
            <div className="vision-tile">
              <img src={api.frameUrl(bundle.id, frameIndex, leftMode)} alt="left" />
              <span className="vision-tile-label">{VIEW_OPTIONS.find(([value]) => value === leftMode)?.[1] || leftMode}</span>
            </div>
            <div className="vision-tile">
              <img src={api.frameUrl(bundle.id, frameIndex, rightMode)} alt="right" />
              <span className="vision-tile-label">{VIEW_OPTIONS.find(([value]) => value === rightMode)?.[1] || rightMode}</span>
            </div>
          </div>
        )}
        {layout === 'grid' && (
          <div className="vision-frame-wrap">
            <img src={api.frameUrl(bundle.id, frameIndex, 'grid')} alt="grid" onClick={() => setZoomed(true)} />
          </div>
        )}
        <div className="vision-hud">
          <span className="hud-chip">t {player.t.toFixed(3)}s</span>
          <span className="hud-chip">clock {frame?.clock || '—'}</span>
          <span className="hud-chip">skew {frame?.skew_ms == null ? '—' : `${frame.skew_ms > 0 ? '+' : ''}${frame.skew_ms.toFixed(1)}ms`}</span>
          <span className="hud-chip warn">离线重建</span>
        </div>
      </div>
      {zoomed && (
        <div className="zoom-overlay">
          <div className="zoom-top">
            <strong style={{ fontSize: 12 }}>视觉画面 · {bundle.name}</strong>
            <span className="mono" style={{ color: 'var(--muted)', fontSize: 10 }}>t={player.t.toFixed(3)}s / frame {frameIndex}</span>
            <span className="tag">点击空白或按 Esc 关闭</span>
            <button className="btn small" style={{ marginLeft: 'auto' }} onClick={() => setZoomed(false)}>关闭</button>
          </div>
          <div className="zoom-img" onClick={() => setZoomed(false)}>
            <img src={api.frameUrl(bundle.id, frameIndex, currentMode)} alt="zoom" />
          </div>
        </div>
      )}
    </div>
  )
}
