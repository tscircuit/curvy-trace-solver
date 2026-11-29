import type { Bounds } from "@tscircuit/math-utils"

export function getSolidObstacleInteriorCost(params: {
  sampledPoints: Float64Array
  numSegments: number
  traceBounds: Bounds
  obstacle: Bounds
  preferredSpacing: number
}): number {
  const {
    sampledPoints,
    numSegments,
    traceBounds,
    obstacle,
    preferredSpacing,
  } = params
  const { minX, maxX, minY, maxY } = obstacle
  if (
    traceBounds.maxX <= minX ||
    maxX <= traceBounds.minX ||
    traceBounds.maxY <= minY ||
    maxY <= traceBounds.minY
  ) {
    return 0
  }

  const effectiveClearance = Math.max(preferredSpacing, 1e-3)
  const spacingSq = effectiveClearance * effectiveClearance
  let penalty = 0

  for (let segIdx = 0; segIdx < numSegments; segIdx++) {
    const a1x = sampledPoints[segIdx * 2]
    const a1y = sampledPoints[segIdx * 2 + 1]
    const a2x = sampledPoints[(segIdx + 1) * 2]
    const a2y = sampledPoints[(segIdx + 1) * 2 + 1]
    const midX = (a1x + a2x) * 0.5
    const midY = (a1y + a2y) * 0.5

    let maxPenetration = 0
    const candidates = [a1x, a1y, midX, midY, a2x, a2y]
    for (let pIdx = 0; pIdx < 6; pIdx += 2) {
      const px = candidates[pIdx]
      const py = candidates[pIdx + 1]
      if (px > minX && px < maxX && py > minY && py < maxY) {
        const exitDepth = Math.min(px - minX, maxX - px, py - minY, maxY - py)
        if (exitDepth > maxPenetration) {
          maxPenetration = exitDepth
        }
      }
    }

    if (maxPenetration > 0) {
      penalty += (effectiveClearance + maxPenetration) ** 2 + 20 * spacingSq
    }
  }

  return penalty
}
