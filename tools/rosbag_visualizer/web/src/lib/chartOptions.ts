import type { EChartsOption } from 'echarts'
import type { EventItem } from '../types'
import { eventTone } from './utils'

export const COLORS = {
  amber: '#8e633e',
  blue: '#4b7383',
  green: '#4b7158',
  red: '#a34d3c',
  purple: '#75658b',
  orange: '#a56744',
  muted: '#7c7566',
  grid: '#e6dfd3',
  text: '#615d50',
}

export function baseAxisStyle(unit = '') {
  return {
    axisLine: { lineStyle: { color: '#c8c0b2' } },
    axisTick: { show: false },
    axisLabel: { color: '#6d675b', fontSize: 11, fontFamily: 'ui-monospace, monospace' },
    splitLine: { lineStyle: { color: '#e6dfd3' } },
    nameTextStyle: { color: '#6d675b', fontSize: 11 },
    name: unit,
    nameGap: 8,
  }
}

export function timeSeriesOption({
  series,
  events = [],
  current,
  start,
  end,
  unit = '',
  zoom = true,
}: {
  series: { name: string; color: string; data: [number, number][]; width?: number; dashed?: boolean }[]
  events?: EventItem[]
  current?: number
  start?: number
  end?: number
  unit?: string
  zoom?: boolean
}): EChartsOption {
  let yMin = Infinity, yMax = -Infinity
  for (const item of series) {
    for (const [, value] of item.data) {
      if (!Number.isFinite(value)) continue
      yMin = Math.min(yMin, value)
      yMax = Math.max(yMax, value)
    }
  }
  if (!Number.isFinite(yMin)) { yMin = 0; yMax = 1 }
  const pad = Math.max(0.02, (yMax - yMin) * 0.12)
  return {
    animation: false,
    backgroundColor: 'transparent',
    grid: { left: 52, right: 14, top: 18, bottom: 24 },
    dataZoom: zoom ? [{ type: 'inside', xAxisIndex: 0, filterMode: 'none' }] : undefined,
    tooltip: {
      trigger: 'axis',
      backgroundColor: '#fcfaf5',
      borderColor: '#c8c0b2',
      textStyle: { color: '#282821', fontSize: 10, fontFamily: 'ui-monospace, monospace' },
      axisPointer: { type: 'line', lineStyle: { color: '#9c9485', type: 'dashed' } },
      valueFormatter: (value: any) => `${Number(value).toFixed(3)}${unit}`,
    },
    xAxis: {
      type: 'value',
      min: start ?? 0,
      max: end,
      ...baseAxisStyle('s'),
      axisLabel: { color: COLORS.text, fontSize: 11, formatter: (value: number) => String(Number(value.toFixed(2))) },
      splitNumber: 6,
      splitLine: { show: false },
    },
    yAxis: {
      type: 'value',
      min: Number.isFinite(yMin) ? yMin - pad : undefined,
      max: Number.isFinite(yMax) ? yMax + pad : undefined,
      ...baseAxisStyle(unit),
      splitNumber: 4,
      axisLine: { show: false },
      axisLabel: { color: '#6d675b', fontSize: 11, fontFamily: 'ui-monospace, monospace', formatter: (value: any) => Number(value).toFixed(2) },
    },
    series: [
      ...series.map((item) => ({
        name: item.name,
        type: 'line' as const,
        data: item.data,
        showSymbol: false,
        sampling: 'lttb' as const,
        lineStyle: { color: item.color, width: item.width ?? 1.6, type: item.dashed ? 'dashed' as const : 'solid' as const },
        itemStyle: { color: item.color },
        emphasis: { focus: 'series' as const },
      })),
      ...(current !== undefined && current >= 0 ? [{
        name: '__cursor',
        type: 'line' as const,
        data: [],
        markLine: {
          silent: true,
          symbol: 'none',
          lineStyle: { color: '#3b5145', width: 1, type: 'solid' as const },
          label: { show: false },
          data: [{ xAxis: current }],
        },
      }] : []),
      ...(events.length ? [{
        name: '__events',
        type: 'line' as const,
        data: [],
        markLine: {
          silent: true,
          symbol: 'none',
          lineStyle: { width: 1, type: 'dotted' as const, color: '#bcb2a0' },
          label: { show: false },
          data: events.slice(0, 24).map((event) => ({
            xAxis: event.t,
            lineStyle: { color: eventTone(event.kind), opacity: 0.48 },
          })),
        },
      }] : []),
    ],
    legend: series.length > 1 ? {
      top: 0,
      right: 8,
      data: series.map((item) => item.name),
      textStyle: { color: '#615d50', fontSize: 11 },
      itemWidth: 10,
      itemHeight: 6,
    } : undefined,
  }
}

export function multiSeriesOption({
  series,
  current,
  start,
  end,
  unit = '',
}: {
  series: { name: string; color: string; data: [number, number][]; dashed?: boolean; yAxisIndex?: number }[]
  current?: number
  start?: number
  end?: number
  unit?: string
}): EChartsOption {
  const option = timeSeriesOption({ series: series.map((item) => ({ ...item, width: 1.2 })), current, start, end, unit })
  return option
}
