export interface Signal {
  label: string
  unit: string
  source: string
  topic: string
  points: [number, number][]
}

export interface FrameRef {
  i: number
  t: number
  record_t: number
  header_t: number | null
  skew_ms: number | null
  clock: string
  file: string
}

export interface Availability {
  state: string
  source: string
  note: string
}

export interface TopicRow {
  name: string
  type: string
  count: number
  fps: number
  max_gap_ms?: number
  decode_errors: number
  status: string
  source: string
}

export interface EventItem {
  id?: string
  kind: string
  label: string
  value?: string
  t: number
  t_end: number
  detail: string
  source: string
  confidence: string
  metrics: Record<string, any>
  logger?: string
  level?: number
}

export interface Anomaly {
  id: string
  rule: string
  title: string
  severity: 'info' | 'warning' | 'critical'
  evidence_class: 'confirmed' | 'inferred'
  t_start: number
  t_end: number
  duration: number
  description: string
  evidence: Record<string, any>
  sources: string[]
  jump_t: number
  recommendation: string
}

export interface BrakeEpisode {
  start: number
  end: number
  command_t: number | null
  stop_t: number | null
  brake_duration: number | null
  coast_m: number | null
  forward_m: number | null
  min_speed: number | null
  status: string
  source: string
}

export interface CurveSegment {
  start: number
  end: number
  duration: number
  net_heading_deg: number
  absolute_turn_deg: number
  distance_m: number
  mean_curvature: number
  peak_curvature: number
  kind: string
  source: string
}

export interface RunBundle {
  capture?: 'telemetry' | null
  id: string
  name: string
  source: string
  bag_path: string
  storage: string
  size_mb: number
  created_at: string
  duration: number
  map: string
  tag: string
  note: string
  git_commit: string
  model: { name: string; md5: string; size_bytes: number }
  params_file: string
  params_source: string
  params_note: string
  topic_count: number
  message_count: number
  decode_errors: Record<string, number>
  topics: TopicRow[]
  availability: Record<string, Availability>
  frames: FrameRef[]
  vision?: any[]
  frame_source: string
  series: Record<string, Signal>
  summary: Record<string, any>
  params: Record<string, Record<string, any>>
  trajectory: { points: [number, number, number, number, number, number, number][]; curve_segments: CurveSegment[] }
  braking: BrakeEpisode[]
  finish: { detected_events: EventItem[]; frames: any[]; source: string; note: string }
  events: EventItem[]
  anomalies: Anomaly[]
  log_count: number
  limitations: string[]
}

export interface RunSummary {
  id: string
  name: string
  source: string
  map: string
  tag: string
  duration: number
  size_mb: number
  created_at: string
  summary: Record<string, any>
  model: { name: string; md5: string }
  git_commit: string
  anomalies: number
  frames: number
  availability: Record<string, string>
}

export interface DetectionItem {
  label: string
  digit: number | null
  confidence: number
  x: number
  y: number
  w: number
  h: number
  cx: number
  cy: number
  track_id: number
}

export interface DetectionFrame {
  t: number
  fps: number
  items: DetectionItem[]
}

export interface YoloTrack {
  id: string
  first_t: number
  last_t: number
  label_counts: Record<string, number>
  label_changes: number
  observations: { t: number; label: string; digit: number | null; confidence: number; cx: number; cy: number; w: number; h: number }[]
  consensus: { t: number; winner: string; share: number; count: number }[]
}

export interface YoloData {
  available: boolean
  reason?: string
  detections: DetectionFrame[]
  tracks: YoloTrack[]
  decisions: EventItem[]
  stats?: Record<string, any>
  limitations: string[]
}

export interface AvoidFrame {
  t: number
  i: number
  kind: string | null
  side: number | null
  area_ratio: number | null
  bottom_ratio: number | null
  road_left?: number | null
  road_right?: number | null
  road_width?: number | null
  in_corridor: boolean | null
  risk: number | null
  very_close: boolean
  repulsion_estimate: number | null
  status: string
}

export interface AvoidEpisode {
  id: string
  start: number
  end: number
  duration: number
  direction: string
  kind: string
  max_area_ratio: number
  max_bottom_ratio: number
  max_risk: number
  max_abs_yaw: number | null
  min_speed: number | null
  direction_flips: number
  direction_latched: boolean
  source: string
}

export interface AvoidData {
  available: boolean
  reason?: string
  frames: AvoidFrame[]
  episodes: AvoidEpisode[]
  params: Record<string, any>
  limitations: string[]
}

export interface LogRow {
  t: number
  name: string
  level: number
  text: string
}

export interface JobStatus {
  id: string
  status: string
  message: string
  progress: number
  runs: string[]
  errors: { path: string; error: string }[]
}

export interface CarBag {
  name: string
  revision: string
  map: '' | 'ring' | 'fork'
  tag: string
  recorded_at: string
  duration: number | null
  size_bytes: number
  has_params: boolean
  supports_telemetry: boolean
  telemetry_run_id?: string | null
  telemetry_downloaded?: boolean
  downloaded: boolean
  run_id: string | null
}

export type CarBagMode = 'full' | 'telemetry'
