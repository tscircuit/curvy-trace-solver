import { expect, test } from "bun:test"
import { sampleTraceIntoSegments } from "lib/sampleTraceIntoSegments"
import { scoreOutputCost } from "lib/scoreOutputCost"
import type { CurvyTraceProblem, OutputTrace } from "lib/types"

const makeProblem = (
  overrides: Partial<CurvyTraceProblem> = {},
): CurvyTraceProblem => ({
  bounds: { minX: 0, maxX: 20, minY: 0, maxY: 20 },
  waypointPairs: [],
  obstacles: [],
  preferredTraceToTraceSpacing: 1,
  preferredObstacleToTraceSpacing: 2,
  ...overrides,
})

test("scoreOutputCost does not self-penalize a single trace without networkId", () => {
  const trace: OutputTrace = {
    waypointPair: { start: { x: 0, y: 10 }, end: { x: 10, y: 10 } },
    points: [
      { x: 0, y: 10 },
      { x: 10, y: 10 },
    ],
  }
  const cost = scoreOutputCost({
    problem: makeProblem(),
    outputTraces: [trace],
    samplesPerTrace: 10,
  })
  expect(cost).toBe(0)
})

test("scoreOutputCost scores obstacles without precomputed outerSegments using preferredObstacleToTraceSpacing", () => {
  const problem = makeProblem({
    preferredTraceToTraceSpacing: 0.5,
    preferredObstacleToTraceSpacing: 2,
    obstacles: [
      {
        minX: 4,
        maxX: 6,
        minY: 4,
        maxY: 6,
        center: { x: 5, y: 5 },
      },
    ],
  })

  // Trace running at y = 7.5 is 1.5 mm from the obstacle top edge (y = 6):
  // clear of trace-to-trace spacing (0.5), but within obstacle spacing (2.0).
  const nearbyTrace: OutputTrace = {
    waypointPair: { start: { x: 0, y: 7.5 }, end: { x: 10, y: 7.5 } },
    points: [
      { x: 0, y: 7.5 },
      { x: 10, y: 7.5 },
    ],
    networkId: "net1",
  }
  const nearbyCost = scoreOutputCost({
    problem,
    outputTraces: [nearbyTrace],
    samplesPerTrace: 10,
  })
  expect(nearbyCost).toBeGreaterThan(0)

  // Trace crossing straight through the obstacle must incur a larger penalty.
  const crossingTrace: OutputTrace = {
    waypointPair: { start: { x: 0, y: 5 }, end: { x: 10, y: 5 } },
    points: [
      { x: 0, y: 5 },
      { x: 10, y: 5 },
    ],
    networkId: "net1",
  }
  const crossingCost = scoreOutputCost({
    problem,
    outputTraces: [crossingTrace],
    samplesPerTrace: 10,
  })
  expect(crossingCost).toBeGreaterThan(nearbyCost)
})

test("sampleTraceIntoSegments handles duplicate consecutive vertices and preserves the final endpoint", () => {
  // Duplicate point at exact sample boundary (0.5) previously caused 0/0 = NaN.
  const withDuplicate = sampleTraceIntoSegments(
    [
      { x: 0, y: 0 },
      { x: 0.5, y: 0 },
      { x: 0.5, y: 0 },
      { x: 1, y: 0 },
    ],
    2,
  )
  expect(withDuplicate).toHaveLength(2)
  for (const { segment } of withDuplicate) {
    expect(Number.isFinite(segment[0].x)).toBe(true)
    expect(Number.isFinite(segment[0].y)).toBe(true)
    expect(Number.isFinite(segment[1].x)).toBe(true)
    expect(Number.isFinite(segment[1].y)).toBe(true)
  }
  expect(withDuplicate.at(-1)!.segment[1]).toEqual({ x: 1, y: 0 })

  // Multi-segment polyline where floating-point accumulation can drift past totalLength.
  const pts = Array.from({ length: 10 }, (_, i) => ({
    x: i * 0.1,
    y: (i % 2) * 0.3,
  }))
  const sampled = sampleTraceIntoSegments(pts, 7)
  expect(sampled).toHaveLength(7)
  expect(sampled.at(-1)!.segment[1]).toEqual(pts.at(-1)!)
})
