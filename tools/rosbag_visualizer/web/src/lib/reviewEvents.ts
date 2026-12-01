import type { Anomaly, RunBundle } from '../types'

export const ANALYSIS = {
  overview: '画面与遥测',
  vision: '视觉处理',
  motion: '运动控制',
  yolo: '数字识别',
  avoid: '红障避让',
  state: '行驶状态',
  trajectory: '行驶轨迹',
  compare: '录包对比',
  data: '数据与参数',
} as const

export type Analysis = keyof typeof ANALYSIS
export type StudioView = 'home' | 'car' | Analysis

export interface ReviewEvent {
  id: string
  time: number
  title: string
  tone: 'critical' | 'warning' | 'event'
  module: Analysis
  description: string
  source: string
  anomaly?: Anomaly
}

const anomalyModules: Record<string, Analysis> = {
  cone_collision_risk: 'avoid',
  brake_abnormal: 'state',
  digit_decision: 'yolo',
  lost_line: 'vision',
  steering_sway: 'motion',
  mux_flap: 'state',
  end_miss: 'state',
  tjunction_miss: 'state',
  line_cross_risk: 'vision',
  camera_drop: 'data',
  odom_anomaly: 'motion',
  speed_tracking: 'motion',
}

const keyKinds: Record<string, { title?: string; module: Analysis; description?: string }> = {
  start: { title: '车辆启动', module: 'state', description: '录包记录了车辆收到启动信号。' },
  yellow_trigger: { title: '识别到黄线', module: 'state', description: '车辆识别到黄线。可在行驶状态中对照停车指令和实际速度。' },
  yellow_stop_start: { title: '黄线停车', module: 'state', description: '车辆进入黄线停车状态。' },
  reverse_brake: { title: '反向制动', module: 'state', description: '控制器在识别黄线后发出反向制动指令。' },
  digit_turn: { module: 'yolo' },
  t_merge_done: { title: '完成 T 区并线', module: 'state', description: '控制器记录了 T 区并线完成。' },
  end_detected: { title: '终点确认，车辆停车', module: 'state', description: '控制器确认终点标记并发出停车指令。' },
  intersection: { module: 'state' },
}

export function buildReviewEvents(bundle: Pick<RunBundle, 'anomalies' | 'events'>) {
  const anomalies = bundle.anomalies.map<ReviewEvent & { anomaly: Anomaly }>((anomaly) => ({
    id: anomaly.id,
    time: anomaly.jump_t,
    title: anomaly.rule === 'end_miss' ? '可能漏识别终点' : anomaly.title,
    tone: anomaly.severity === 'critical' ? 'critical' : 'warning',
    module: anomalyModules[anomaly.rule] ?? 'state',
    description: anomaly.rule === 'cone_collision_risk'
      ? '车辆行驶时，画面下方的红锥可能靠近可通行区域。'
      : anomaly.description.split(' / ')[0]
          .replace('录制状态为 LOST', '车辆丢线，')
          .replace('两层视觉 END 确认日志', '终点确认记录')
          .replace('/cmd_vel_stop', '停车指令')
          .replaceAll('Odom', '里程计'),
    source: anomaly.evidence_class === 'confirmed' ? '记录确认' : '分析推断',
    anomaly,
  }))
  const firstStart = bundle.events.find((event) => event.kind === 'start')?.t ?? 0
  const yellowTimes = bundle.events.filter((event) => event.kind === 'yellow_trigger' || event.kind === 'yellow_stop_start')
  const normal = bundle.events.flatMap<ReviewEvent & { kind: string }>((event, index) => {
    let key = keyKinds[event.kind]
    if (event.kind === 'yellow_stop_start' &&
        yellowTimes.some((yellow) => yellow.kind === 'yellow_trigger' && Math.abs(yellow.t - event.t) < 0.25)) return []
    if (event.kind === 'state' && event.value === 'yellow_line_detected' &&
        !yellowTimes.some((yellow) => Math.abs(yellow.t - event.t) < 0.25)) {
      key = { title: '黄线停车', module: 'state', description: '车辆进入黄线停车状态。' }
    }
    if (event.kind === 'state' && event.value === 'lost' && event.t >= firstStart &&
        !anomalies.some((item) => item.anomaly?.rule === 'lost_line' && Math.abs(item.time - event.t) < 0.25)) {
      key = { title: '车辆丢线', module: 'vision', description: '录包中的巡线状态切换为丢线。' }
    }
    if (!key) return []
    const digit = event.kind === 'digit_turn' ? event.metrics.digit ?? event.label.match(/\d+$/)?.[0] : null
    return [{
      id: `event-${index}`,
      time: event.t,
      kind: event.kind,
      title: digit != null ? `识别数字 ${digit} 后转向` : key.title ?? event.label,
      tone: 'event',
      module: key.module,
      description: key.description ?? (digit != null ? '控制器记录了这次数字识别与转向决策。' : event.detail),
      source: event.source === 'recorded' ? '录包记录' : '分析推断',
    }]
  })
  const ordered = [...anomalies, ...normal].sort((a, b) => a.time - b.time)
  const priority = { critical: 0, warning: 1, info: 2 }
  const prioritized = [...anomalies].sort((a, b) =>
    priority[a.anomaly.severity] - priority[b.anomaly.severity] || a.time - b.time,
  )
  const finishEvents = normal.filter((event) => event.kind === 'end_detected')
  const drivingEvents = normal.filter((event) => event.kind !== 'end_detected' && event.kind !== 'start')
  const starts = normal.filter((event) => event.kind === 'start')
  const featured = [...prioritized, ...finishEvents, ...drivingEvents, ...starts]
    .slice(0, 4)
    .sort((a, b) => a.time - b.time)
  return { ordered, featured }
}
