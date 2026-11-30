import type { AvoidData, JobStatus, LogRow, RunBundle, RunSummary, YoloData } from './types'

async function getJSON<T>(url: string): Promise<T> {
  const response = await fetch(url)
  if (!response.ok) {
    const text = await response.text()
    throw new Error(`${response.status}: ${text}`)
  }
  return response.json()
}

export const api = {
  health: () => getJSON<{ status: string; runs: number; version: string }>('/api/health'),
  config: () => getJSON<{ repo_root: string; cache_root: string; default_scan_roots: string[] }>('/api/config'),
  runs: () => getJSON<{ runs: RunSummary[] }>('/api/runs'),
  run: (id: string) => getJSON<RunBundle>(`/api/runs/${id}`),
  yolo: (id: string) => getJSON<YoloData>(`/api/runs/${id}/yolo`),
  avoid: (id: string) => getJSON<AvoidData>(`/api/runs/${id}/avoid`),
  logs: (id: string) => getJSON<{ logs: LogRow[] }>(`/api/runs/${id}/logs`),
  discover: (root: string) => getJSON<{ root: string; bags: any[] }>(`/api/discover?root=${encodeURIComponent(root)}`),
  importRuns: async (paths: string[]) => {
    const response = await fetch('/api/runs/import', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ paths }),
    })
    if (!response.ok) throw new Error(await response.text())
    return response.json() as Promise<{ job_id: string; count: number }>
  },
  job: (id: string) => getJSON<JobStatus>(`/api/jobs/${id}`),
  remove: async (id: string) => {
    const response = await fetch(`/api/runs/${id}`, { method: 'DELETE' })
    if (!response.ok) throw new Error(await response.text())
    return response.json()
  },
  segment: (id: string, start: number, end: number) =>
    getJSON<any>(`/api/runs/${id}/segment?start=${start}&end=${end}`),
  compare: async (ids: string[]) => {
    const response = await fetch('/api/compare', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ ids, align: 'time' }),
    })
    if (!response.ok) throw new Error(await response.text())
    return response.json()
  },
  frameUrl: (id: string, index: number, mode = 'raw') => `/api/runs/${id}/frame/${index}?mode=${mode}`,
  frameAt: (id: string, t: number, mode = 'raw') => `/api/runs/${id}/frame_at?t=${t}&mode=${mode}`,
}
