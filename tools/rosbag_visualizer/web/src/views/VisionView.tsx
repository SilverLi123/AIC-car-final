import { VisionPanel } from '../components/VisionPanel'
import { usePlayback } from '../lib/playback'
import type { RunBundle } from '../types'
import { binarySearchFrame, fmtMetric } from '../lib/utils'

export function VisionView({ bundle }: { bundle: RunBundle }) {
  const player = usePlayback()
  const vision = bundle.vision?.[player.frameIndex]
  const red = vision?.red
  return (
    <div style={{ flex: 1, minHeight: 0, display: 'flex', flexDirection: 'column' }}>
      <VisionPanel bundle={bundle} />
      <div style={{
        display: 'flex', gap: 18, alignItems: 'center', padding: '7px 14px',
        borderTop: '1px solid var(--line)', background: '#0d1014', fontSize: 10,
        fontFamily: 'ui-monospace, monospace', color: '#8c96a7', overflowX: 'auto', whiteSpace: 'nowrap',
      }}>
        <span>NEAR {fmtMetric(vision?.near, 1)} px</span>
        <span>FAR {fmtMetric(vision?.far, 1)} px</span>
        <span>TARGET {vision?.target ? `${vision.target[0].toFixed(0)}, ${vision.target[1].toFixed(0)}` : '—'}</span>
        <span>ERR {fmtMetric(vision?.error, 3)}</span>
        <span>CURVE {fmtMetric(vision?.curve_level, 2)} {vision?.reverse_curve ? 'REVERSE' : ''}</span>
        <span style={{ color: vision?.yellow_detected ? '#e5b568' : '#5c6574' }}>YELLOW {vision?.yellow_detected ? `${(vision.yellow_ratio * 100).toFixed(2)}%` : 'NO'}</span>
        <span style={{ color: red?.kind ? '#e2685e' : '#5c6574' }}>RED {red?.kind ? `${red.kind.toUpperCase()} · bottom ${fmtMetric(red.bottom_ratio, 2)} · risk ${fmtMetric(red.risk, 2)}` : '—'}</span>
        <span>CENTER {(() => { const pts = bundle.series.centroid_x?.points || []; const idx = binarySearchFrame(pts.map((p) => p[0]), vision?.t || 0); return fmtMetric(pts[idx]?.[1], 3) })()}</span>
      </div>
    </div>
  )
}
