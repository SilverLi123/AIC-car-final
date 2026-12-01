import { VisionPanel } from '../components/VisionPanel'
import { usePlayback } from '../lib/playback'
import type { RunBundle } from '../types'
import { fmtMetric, latestPoint } from '../lib/utils'

export function VisionView({ bundle }: { bundle: RunBundle }) {
  const player = usePlayback()
  const vision = bundle.vision?.[player.frameIndex]
  const red = vision?.red
  const center = latestPoint(bundle.series.centroid_x?.points, player.t)?.[1]

  return (
    <div className="vision-analysis">
      <VisionPanel bundle={bundle} />
      <details className="vision-readouts">
        <summary>巡线识别数值</summary>
        <div>
          <span>近处偏差 {fmtMetric(vision?.near, 1, ' px')}</span>
          <span>远处偏差 {fmtMetric(vision?.far, 1, ' px')}</span>
          <span>目标点 {vision?.target ? `${vision.target[0].toFixed(0)}, ${vision.target[1].toFixed(0)}` : '—'}</span>
          <span>巡线误差 {fmtMetric(vision?.error, 3)}</span>
          <span>弯道强度 {fmtMetric(vision?.curve_level, 2)} {vision?.reverse_curve ? '反向弯' : ''}</span>
          <span>黄线占比 {vision?.yellow_detected ? fmtMetric(vision.yellow_ratio * 100, 2, '%') : '—'}</span>
          <span>红障 {red?.kind ? `接触位置 ${fmtMetric(red.bottom_ratio, 2)} · 风险 ${fmtMetric(red.risk, 2)}` : '—'}</span>
          <span>巡线中心 {fmtMetric(center, 3)}</span>
        </div>
      </details>
    </div>
  )
}
