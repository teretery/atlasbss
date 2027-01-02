const Types = require("@s/types")
const BuildNearestIndex = require("@s/movement/pathfinding/nearest")

const Waypoints: Types.Waypoints = require("@s/movement/pathfinding/mesh_data/waypoints")
local nearest_index: typeof(BuildNearestIndex(Waypoints))?

const filter: { Instance } = {
	workspace.Map,
	workspace.Gates,
	workspace:FindFirstChild("Leaderboards"),
}

for _, v in workspace.Decorations:GetDescendants() do
	if v:IsA("Model") then
		table.insert(filter, v)
	end
end

const params = RaycastParams.new()
params.FilterDescendantsInstances = filter
params.FilterType = Enum.RaycastFilterType.Include

const START_LIMIT = 100
const START_LIMIT_SQ = START_LIMIT * START_LIMIT

-- The start node must be on roughly the same level as the player: picking a
-- node far below (player standing on a platform/roof) made the first walk
-- segment head horizontally toward a point in the air far underfoot.
const START_MAX_VERTICAL = 12
const DESTINATION_MAX_VERTICAL = 20

const function FindNodes(
	start: Vector3,
	destination: Vector3?,
	points: Types.Waypoints,
	blocked_nodes: Types.BlockedNodes?,
	start_max_vertical: number?,
	start_raycast: boolean?
): (number?, number?)
	if points == Waypoints then
		const nearest = nearest_index or BuildNearestIndex(Waypoints)
		nearest_index = nearest

		const from = nearest(
			start,
			START_LIMIT,
			if start_raycast == false then nil else params,
			blocked_nodes,
			if start_max_vertical then start_max_vertical else START_MAX_VERTICAL
		)
		return from,
			if destination then nearest(destination, nil, params, blocked_nodes, DESTINATION_MAX_VERTICAL) else nil
	end

	local start_serial: number?
	local start_best = START_LIMIT_SQ

	local goal_serial: number?
	local goal_best = math.huge

	for serial, position in points do
		if blocked_nodes and blocked_nodes[serial] then
			continue
		end

		const diff = position - start
		const start_dist = diff:Dot(diff)

		if start_dist < start_best and not workspace:Raycast(start, diff, params) then
			start_serial = serial
			start_best = start_dist
		end

		if destination then
			const goal_diff = destination - position
			const goal_dist = goal_diff:Dot(goal_diff)

			if goal_dist < goal_best then
				goal_serial = serial
				goal_best = goal_dist
			end
		end
	end

	return start_serial, goal_serial
end

const function HasObstacle(from: Vector3, to: Vector3): boolean
	return workspace:Raycast(from, to - from, params) ~= nil
end

return {
	Find = FindNodes,
	HasObstacle = HasObstacle,
}
