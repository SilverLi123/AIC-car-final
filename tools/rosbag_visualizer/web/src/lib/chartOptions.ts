import type { EChartsOption } from 'echarts'
import type { EventItem } from '../types'
import { eventTone } from './utils'

export const COLORS = {
  amber: '#e5b568',
  blue: '#79a8e8',
  green: '#7fc79b',
  red: '#e2685e',
  purple: '#ae8bd8',
  orange: '#d9895b',
  muted: '#6f7a8c',
  grid: '#20252d',
  text: '#8c96a7',
}

export function baseAxisStyle(unit = '') {
  return {
    axisLine: { lineStyle: { color: '#2a303a' } },
    axisTick: { show: false },
    axisLabel: { color: '#697384', fontSize: 9, fontFamily: 'ui-monospace, monospace' },
    splitLine: { lineStyle: { color: '#191e25' } },
    nameTextStyle: { color: '#5c6574', fontSize: 9 },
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
  height = 190,
  zoom = true,
}: {
  series: { name: string; color: string; data: [number, number][]; width?: number; dashed?: boolean }[]
  events?: EventItem[]
  current?: number
  start?: number
  end?: number
  unit?: string
  height?: number
  zoom?: boolean
}): EChartsOption {
  const all = series.flatMap((item) => item.data)
  const yMin = all.length ? Math.min(...all.map((p) => p[1])) : 0
  const yMax = all.length ? Math.max(...all.map((p) => p[1])) : 1
  const pad = Math.max(0.02, (yMax - yMin) * 0.12)
  return {
    animation: false,
    backgroundColor: 'transparent',
    grid: { left: 52, right: 14, top: 18, bottom: zoom ? 24 : 24 },
    dataZoom: zoom ? [{ type: 'inside', xAxisIndex: 0, filterMode: 'none' }] : undefined,
    tooltip: {
      trigger: 'axis',
      backgroundColor: 'rgba(12,15,19,.96)',
      borderColor: '#2a303a',
      textStyle: { color: '#e9ebef', fontSize: 10, fontFamily: 'ui-monospace, monospace' },
      axisPointer: { type: 'line', lineStyle: { color: '#556070', type: 'dashed' } },
      valueFormatter: (value: any) => `${Number(value).toFixed(3)}${unit}`,
    },
    xAxis: {
      type: 'value',
      min: start ?? 0,
      max: end,
      ...baseAxisStyle('s'),
      splitNumber: 6,
    },
    yAxis: {
      type: 'value',
      min: Number.isFinite(yMin) ? yMin - pad : undefined,
      max: Number.isFinite(yMax) ? yMax + pad : undefined,
      ...baseAxisStyle(unit),
      splitNumber: 4,
      axisLabel: { color: '#697384', fontSize: 9, fontFamily: 'ui-monospace, monospace', formatter: (value: any) => Number(value).toFixed(2) },
    },
    series: [
      ...series.map((item) => ({
        name: item.name,
        type: 'line' as const,
        data: item.data,
        showSymbol: false,
        sampling: 'lttb' as const,
        lineStyle: { color: item.color, width: item.width ?? 1.2, type: item.dashed ? 'dashed' as const : 'solid' as const },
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
          lineStyle: { color: '#e5b568', width: 1, type: 'solid' as const },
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
          lineStyle: { width: 1, type: 'dotted' as const, color: '#4a5361' },
          label: { show: false },
          data: events.slice(0, 24).map((event) => ({
            xAxis: event.t,
            lineStyle: { color: eventTone(event.kind) },
          })),
        },
      }] : []),
    ],
    legend: series.length > 1 ? {
      top: 0,
      right: 8,
      data: series.map((item) => item.name),
      textStyle: { color: '#8c96a7', fontSize: 9 },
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
