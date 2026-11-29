import { expect, test } from "bun:test"
import { CurvyTraceSolver } from "../lib/CurvyTraceSolver"
import type { CurvyTraceProblem } from "../lib/types"

test("CurvyTraceSolver routes around solid obstacle interior instead of trapping curve inside hollow walls", () => {
  const obstacle = {
    minX: 33,
    minY: 10,
    maxX: 190,
    maxY: 167,
    center: { x: 111.5, y: 88.5 },
    networkId: "obs_ic",
  }

  const problem: CurvyTraceProblem = {
    bounds: { minX: 0, minY: 0, maxX: 200, maxY: 200 },
    waypointPairs: [
      {
        start: { x: 0, y: 140 },
        end: { x: 60, y: 200 },
        networkId: "n1",
      },
    ],
    obstacles: [obstacle],
    preferredTraceToTraceSpacing: 0.5,
    preferredObstacleToTraceSpacing: 0.5,
  }

  const solver = new CurvyTraceSolver(problem)
  solver.solve()

  expect(solver.outputTraces).toHaveLength(1)
  const pointsInsideObstacle = solver.outputTraces[0].points.filter(
    (pt) =>
      pt.x >= obstacle.minX &&
      pt.x <= obstacle.maxX &&
      pt.y >= obstacle.minY &&
      pt.y <= obstacle.maxY,
  )
  expect(pointsInsideObstacle).toEqual([])
})

test("CurvyTraceSolver still permits traces sharing networkId with an obstacle", () => {
  const sharedObstacle = {
    minX: 33,
    minY: 10,
    maxX: 190,
    maxY: 167,
    center: { x: 111.5, y: 88.5 },
    networkId: "shared_net",
  }

  const problem: CurvyTraceProblem = {
    bounds: { minX: 0, minY: 0, maxX: 200, maxY: 200 },
    waypointPairs: [
      {
        start: { x: 0, y: 140 },
        end: { x: 60, y: 200 },
        networkId: "shared_net",
      },
    ],
    obstacles: [sharedObstacle],
    preferredTraceToTraceSpacing: 0.5,
    preferredObstacleToTraceSpacing: 0.5,
  }

  const solver = new CurvyTraceSolver(problem)
  solver.solve()

  expect(solver.solved).toBe(true)
  expect(solver.outputTraces).toHaveLength(1)
})
