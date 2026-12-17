import type { Position } from './monitoring'

// 只存这个浏览器看见的轨迹。原点属于设备会话，重锚前后的坐标不能相连。
type Point = Pick<Position, 'north' | 'east' | 'aided'> & { start: boolean }
export interface Track {
  session: string | null
  origin: number | null
  source: Position['source'] | null
  last: number | null
  gpsState: number | null
  resetCount: number | null
  points: Point[]
  live: boolean
}
export const emptyTrack = (): Track => ({ session: null, origin: null, source: null, last: null,
  gpsState: null, resetCount: null, points: [], live: false })

export function appendPosition(track: Track, session: string | null, position: Position | null): Track {
  // 暂时断链时保留上次实收的线段，只撤下当前位置。新连接才拥有新轨迹。
  if (!session) return track.live ? { ...track, live: false } : track
  if (track.session !== session) track = { ...emptyTrack(), session }
  if (!position || position.session !== session || position.origin === null) {
    return track.live ? { ...track, live: false } : track
  }
  const { origin, source, north, east, aided, gpsState, resetCount } = position
  const time = Date.parse(position.received)
  if (![time, north, east].every(Number.isFinite)) return track.live ? { ...track, live: false } : track
  if (origin !== track.origin || source !== track.source) track = { ...emptyTrack(), session, origin, source }
  if (time === track.last) return track
  const lastPoint = track.points.at(-1)
  // 重锚不会分配新原点。失去辅助/重新捕获后恢复定位时断笔；旧 UGPS 还可直接比较计数。
  const recovered = (track.gpsState === 3 || track.gpsState === 4) && (gpsState === 1 || gpsState === 2)
  const reset = resetCount != null && track.resetCount != null && resetCount !== track.resetCount
  const dt = track.last === null ? 0 : (time - track.last) / 1000
  // 浏览器可能漏看中间状态。按 gnss_navigation.c 默认速度 5 m/s 和定位标准差 5 m
  // 的跳变检查量级保守断笔。只影响画线，所有实收点和估计器有效性判断保持不变。
  const jump = lastPoint && Math.hypot(north - lastPoint.north, east - lastPoint.east) > 5 * dt + 3 * Math.SQRT2 * 5
  const start = !track.live || track.last === null || time < track.last ||
    time - track.last > position.staleAfterMs || recovered || reset || !!jump
  // 静止或重复推送时只更新时间，限制长时间试验中的绘制开销。
  if (!start && lastPoint?.north === north && lastPoint.east === east && lastPoint.aided === aided) {
    return { ...track, last: time, gpsState, resetCount }
  }
  let points = track.points
  if (points.length >= 4096) {
    // 对旧段降采样。被跳过的点中只要有一次断流，就从下一保留点另起一笔。
    const older: Point[] = []
    for (let i = 0; i < 3072; i += 2) {
      older.push({ ...points[i], start: points[i].start || (i > 0 && points[i - 1].start) })
    }
    points = [...older, { ...points[3072], start: points[3071].start || points[3072].start }, ...points.slice(3073)]
  }
  return { ...track, last: time, gpsState, resetCount, live: true, points: [...points, { north, east, aided, start }] }
}

// 米制平面，x 向东、y 向北。用同一个尺度投影两轴，保留原点和最小视野。
export function projectTrack(points: Point[], width: number, height: number) {
  let minE = 0, maxE = 0, minN = 0, maxN = 0
  for (const point of points) {
    minE = Math.min(minE, point.east)
    maxE = Math.max(maxE, point.east)
    minN = Math.min(minN, point.north)
    maxN = Math.max(maxN, point.north)
  }
  const scale = Math.min(Math.max(1, width - 100) / Math.max(6, maxE - minE),
    Math.max(1, height - 96) / Math.max(6, maxN - minN))
  const x0 = (width - (minE + maxE) * scale) / 2
  const y0 = (height + (minN + maxN) * scale) / 2
  const base = 10 ** Math.floor(Math.log10(60 / scale))
  const metres = ([1, 2, 5, 10].find(n => n * base * scale >= 60) ?? 10) * base
  let aidedPath = '', driftPath = '', last = ''
  for (const point of points) {
    const pixel = (x0 + point.east * scale).toFixed(2) + ',' + (y0 - point.north * scale).toFixed(2)
    if (!point.start && last) {
      const segment = 'M' + last + 'L' + pixel
      if (point.aided) aidedPath += segment
      else driftPath += segment
    }
    last = pixel
  }
  const end = points.at(-1)
  return { x0, y0, grid: metres * scale, metres: Number(metres.toPrecision(3)), aidedPath, driftPath,
    end: end ? { x: x0 + end.east * scale, y: y0 - end.north * scale, aided: end.aided } : null }
}
