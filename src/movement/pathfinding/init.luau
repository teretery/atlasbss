const Types = require("@s/types")
const State = require("@s/state")
const Config = require("@s/core/config")
const StateConfig = Config.State

const SearchModule = require("@s/movement/pathfinding/search")
const SearchRoutes = SearchModule.SearchRoutes
const Blocked = require("@s/movement/pathfinding/route_rules")
const RunCustomPath = require("@s/movement/pathfinding/paths")

const FindNodesModule = require("@s/movement/pathfinding/find_nodes")
const FindNodes = FindNodesModule.Find
const HasObstacle = FindNodesModule.HasObstacle

const Walk = require("@s/movement/walk")
const DistanceSq = Walk.HorizontalDistanceSquared
const Stopped = Walk.Stopped
const InAir = Walk.InAir
const Jump = Walk.Jump
const WalkTo = Walk.WalkTo

const Services = require("@s/services")
const WaitWhile = Services.WaitWhile
const Player = Services.LocalPlayer

export type Waypoint = {
	read Position: Vector3,
	read Label: string,
	read Id: number?,
}

export type Path = { Waypoint }
export type Connections = { [number]: { [number]: string? } }
export type Waypoints = { Vector3 }
export type BlockedEdges = { [number]: { [number]: boolean? } }

const Waypoints: Waypoints = require("@s/movement/pathfinding/mesh_data/waypoints")
const Connections = require("@s/movement/pathfinding/mesh_data/connections") :: Connections
const EdgeRules = require("@s/movement/pathfinding/mesh_data/edge_rules") :: Types.EdgeRules
const NodeRules = require("@s/movement/pathfinding/mesh_data/node_rules") :: Types.NodeRules
const CannonLinks = require("@s/movement/pathfinding/mesh_data/cannonlinks") :: Connections
const JumpLinks = require("@s/movement/pathfinding/mesh_data/jumplinks") :: Connections
const PortalLinks = require("@s/movement/pathfinding/mesh_data/portallinks") :: Connections
const JumpReach = require("@s/movement/pathfinding/jump_reach")

local cannon_enabled = false
local jump_enabled = false
local links_version = 0

const function apply_links(links: Connections, enabled: boolean)
	links_version += 1
	for from, edges in links do
		const neighbors = Connections[from]

		for to, label in edges do
			neighbors[to] = if enabled then label else nil
		end
	end
end

-- Live edge validation -------------------------------------------------------
-- The static mesh can contain edges that now cut through obstacles or over
-- open air (long leaps, steep drops). Plain ("") edges are validated against
-- the live world once and cached for the session: an obstacle ray along the
-- segment at body height, plus ground-support rays under suspicious edges
-- (long or steep) so routes don't walk "through the air".

const LIFT = Vector3.new(0, 2, 0)
const EDGE_CACHE_STRIDE = 8192

local edge_risk_cache: { [number]: number } = {}
local ground_params: RaycastParams? = nil
local ground_params_character: Model? = nil

Config.Subscribe("hide_decorations", function()
	table.clear(edge_risk_cache)
end)

const function get_ground_params(): RaycastParams
	if not ground_params then
		const params = RaycastParams.new()
		params.FilterType = Enum.RaycastFilterType.Exclude
		ground_params = params
	end

	const character = State.Character
	if ground_params_character ~= character then
		ground_params_character = character
		ground_params.FilterDescendantsInstances = if character then { character } else {}
	end

	return ground_params
end

--- Dense ground-profile probe along a straight segment: samples the actual
--- ground height every ~`step` studs and returns the parameter of the first
--- sample where walking breaks -- no ground at all, a cliff drop, a wall
--- rise, or a final height that doesn't match the target. A gradual slope
--- (convex or concave) passes; a chasm between two plateaus fails at the
--- far rise, a fall-off edge fails at the drop.
const function ground_fail_t(
	from_pos: Vector3,
	to_pos: Vector3,
	from_ground_y: number,
	to_ground_y: number,
	step: number
): number?
	const dx = to_pos.X - from_pos.X
	const dz = to_pos.Z - from_pos.Z
	const horiz = math.sqrt(dx * dx + dz * dz)

	if horiz < step * 0.5 then
		return nil
	end

	const steps = math.min(40, math.ceil(horiz / step))
	const step_len = horiz / steps
	const max_drop = math.max(9, step_len * 2.2)
	const max_rise = math.max(5, step_len * 1.25)
	const origin_y = math.max(from_ground_y, to_ground_y) + 12
	const params = get_ground_params()
	local previous_y: number? = nil

	for i = 0, steps do
		const t = i / steps
		const origin = Vector3.new(from_pos.X + dx * t, origin_y, from_pos.Z + dz * t)
		const hit = workspace:Raycast(origin, Vector3.new(0, -80, 0), params)

		if not hit then
			return t
		end

		const ground_y = hit.Position.Y

		if previous_y then
			const dy = ground_y - previous_y
			if dy < -max_drop or dy > max_rise then
				return t
			end
		elseif math.abs(ground_y - from_ground_y) > 7 then
			return t
		end

		previous_y = ground_y
	end

	if previous_y and math.abs(previous_y - to_ground_y) > 7 then
		return 1
	end

	return nil
end

--- Side-ground scan along a segment: probes the ground 4 studs to each side
--- of the centreline. Returns the parameter of the first "cliff hug" sample
--- (ground on exactly one side -- walking it means hugging a cliff edge,
--- where the character slips off and falls), plus whether any sample had no
--- ground on either side (narrow bridge-like crossing).
const function hug_scan(
	from_pos: Vector3,
	to_pos: Vector3,
	from_ground_y: number,
	to_ground_y: number,
	step: number
): (number?, boolean)
	const dx = to_pos.X - from_pos.X
	const dz = to_pos.Z - from_pos.Z
	const horiz = math.sqrt(dx * dx + dz * dz)

	if horiz < 8 then
		return nil, false
	end

	const perp_x = -dz / horiz
	const perp_z = dx / horiz
	const steps = math.max(2, math.min(32, math.ceil(horiz / step)))
	const params = get_ground_params()
	local bridge = false

	const origin_y = math.max(from_ground_y, to_ground_y) + 12

	for i = 1, steps - 1 do
		const t = i / steps
		const cx = from_pos.X + dx * t
		const cz = from_pos.Z + dz * t

		-- side ground is judged against the actual centreline height here,
		-- not a linear interpolation (slopes are convex/concave)
		const center_hit = workspace:Raycast(Vector3.new(cx, origin_y, cz), Vector3.new(0, -80, 0), params)

		if not center_hit then
			continue
		end

		const expected_y = center_hit.Position.Y
		local supported = 0

		for _, side in { -4, 4 } do
			const origin = Vector3.new(cx + perp_x * side, expected_y + 8, cz + perp_z * side)
			const hit = workspace:Raycast(origin, Vector3.new(0, -24, 0), params)

			if hit and hit.Position.Y >= expected_y - 10 and hit.Position.Y <= expected_y + 4 then
				supported += 1
			end
		end

		if supported == 1 then
			return t, bridge
		elseif supported == 0 then
			bridge = true
		end
	end

	return nil, bridge
end

--- Live risk of a plain mesh edge: -1 = unusable (missing node), >= 0 =
--- extra cost penalty. Obstacles on the segment chord, edges over
--- gaps/drops and cliff-hugging edges get large penalties (not blocks: the
--- chord ray also clips legit slope edges, so hard-blocking empties the
--- graph and falls back to the raw mesh). The planner then prefers a
--- grounded detour up front instead of walking to the edge and falling
--- back mid-route, while risky edges remain a last resort.
const function edge_risk(from_serial: number, to_serial: number, waypoints: Waypoints): number
	const key = from_serial * EDGE_CACHE_STRIDE + to_serial
	const cached = edge_risk_cache[key]
	if cached ~= nil then
		return cached
	end

	const from_pos = waypoints[from_serial]
	const to_pos = waypoints[to_serial]
	local risk = 0

	if not from_pos or not to_pos then
		risk = -1
	else
		const delta = to_pos - from_pos
		const length = delta.Magnitude

		if HasObstacle(from_pos + LIFT, to_pos + LIFT) then
			risk += 150
		end

		if length >= 8 then
			if ground_fail_t(from_pos, to_pos, from_pos.Y, to_pos.Y, 6) then
				risk += 100 + math.abs(delta.Y) * 3
			end

			const hug_t, bridge = hug_scan(from_pos, to_pos, from_pos.Y, to_pos.Y, 6)
			if hug_t then
				risk += 60
			end
			if bridge then
				risk += 20
			end
		end
	end

	edge_risk_cache[key] = risk
	return risk
end

--- Ground support under a straight segment, for the approach segment from
--- the player (`start`, a root position whose feet are ~3 studs below) to a
--- mesh node (whose Y is the ground there). Rejects approach segments that
--- leave the ground halfway -- e.g. heading at face height toward a node on
--- a lower level across a cliff edge or a roof corner.
const function segment_ground_ok(start: Vector3, target: Vector3): boolean
	if ground_fail_t(start, target, start.Y - 3, target.Y, 4) then
		return false
	end

	const hug_t = hug_scan(start, target, start.Y - 3, target.Y, 4)
	return hug_t == nil
end

--- When the straight approach crosses a gap (chasm, plateau corner), find a
--- single detour point around the gap -- offset perpendicular to the
--- segment, snapped to the ground at the expected height -- such that both
--- halves of the approach have ground support all the way.
const function find_via_point(start: Vector3, target: Vector3): Vector3?
	const start_ground_y = start.Y - 3
	local fail_t = ground_fail_t(start, target, start_ground_y, target.Y, 4)

	if not fail_t then
		fail_t = hug_scan(start, target, start_ground_y, target.Y, 4)
	end

	if not fail_t then
		return nil
	end

	const dx = target.X - start.X
	const dz = target.Z - start.Z
	const horiz = math.sqrt(dx * dx + dz * dz)

	if horiz < 1 then
		return nil
	end

	const along = Vector3.new(dx / horiz, 0, dz / horiz)
	const perp = Vector3.new(-along.Z, 0, along.X)
	const gap_x = start.X + dx * fail_t
	const gap_z = start.Z + dz * fail_t
	const expected_y = start_ground_y + (target.Y - start_ground_y) * fail_t
	const params = get_ground_params()

	for _, dist in { 8, 14, 22, 34, 50 } do
		for _, side in { 1, -1 } do
			for _, along_off in { 0, -10, 10, -20, 20 } do
				const cx = gap_x + perp.X * side * dist + along.X * along_off
				const cz = gap_z + perp.Z * side * dist + along.Z * along_off
				const origin = Vector3.new(cx, expected_y + 12, cz)
				const hit = workspace:Raycast(origin, Vector3.new(0, -24, 0), params)

				if not hit or math.abs(hit.Position.Y - expected_y) > 5 then
					continue
				end

				const via = Vector3.new(cx, hit.Position.Y, cz)

				const first_half_ok = ground_fail_t(start, via, start_ground_y, hit.Position.Y, 4) == nil
					and hug_scan(start, via, start_ground_y, hit.Position.Y, 4) == nil
				const second_half_ok = ground_fail_t(via, target, hit.Position.Y, target.Y, 4) == nil
					and hug_scan(via, target, hit.Position.Y, target.Y, 4) == nil

				if first_half_ok and second_half_ok then
					return via
				end
			end
		end
	end

	return nil
end

-- First-segment approach via Roblox PathfindingService: its navmesh knows
-- about chasms, slopes and ledges that straight-line sampling misjudges in
-- this multi-level world (e.g. it reports NoPath across a chasm to the next
-- plateau, and a proper downhill route to lower nodes). Results are cached
-- per start node + coarse start cell.
local pathfinding_service: PathfindingService? = nil
local pathfinding_failed = false

type PsCacheEntry = {
	Cell: string,
	Points: Path,
	Ok: boolean,
}

local ps_cache: { [number]: PsCacheEntry } = {}

const function ps_approach(start: Vector3, target_serial: number, target_pos: Vector3): Path?
	if pathfinding_failed then
		return nil
	end

	if not pathfinding_service then
		const ok, service = pcall(function()
			return game:GetService("PathfindingService")
		end)

		if not ok or not service then
			pathfinding_failed = true
			return nil
		end

		pathfinding_service = service
	end

	const cell = string.format("%d,%d,%d", math.floor(start.X / 8), math.floor(start.Y / 8), math.floor(start.Z / 8))
	const cached = ps_cache[target_serial]

	if cached and cached.Cell == cell then
		return if cached.Ok then cached.Points else nil
	end

	const path = pathfinding_service:CreatePath({
		AgentRadius = 2,
		AgentHeight = 5,
		AgentCanJump = true,
		AgentCanClimb = false,
	})
	const computed = pcall(function()
		path:ComputeAsync(start, target_pos)
	end)

	if not computed or path.Status ~= Enum.PathStatus.Success then
		ps_cache[target_serial] = { Cell = cell, Points = {}, Ok = false }
		return nil
	end

	const waypoints = path:GetWaypoints()
	const points: Path = {}

	for i, waypoint in waypoints do
		-- last waypoint is the target node itself; the mesh route covers it
		if i == #waypoints then
			break
		end

		local label = ""
		if
			waypoint.Action == Enum.PathWaypointAction.Jump
			and i < #waypoints
			and waypoints[i + 1].Position.Y > waypoint.Position.Y + 2
		then
			label = "Jump"
		end

		-- Skip the first waypoint (it's just the ground under `start`, so
		-- walking to it pulls the character backward) and drop dense
		-- near-duplicate points along a straight downhill run.
		const previous = points[#points]
		if previous and label == "" and previous.Label == "" then
			const dx = waypoint.Position.X - previous.Position.X
			const dz = waypoint.Position.Z - previous.Position.Z
			if dx * dx + dz * dz < 6 * 6 then
				continue
			end
		end

		points[#points + 1] = { Position = waypoint.Position, Label = label }
	end

	ps_cache[target_serial] = { Cell = cell, Points = points, Ok = true }
	return points
end

const START_NODE_TRIES = 6
const START_NODE_TRIES_PHASE2 = 16

local vault_ray_params = RaycastParams.new()
vault_ray_params.FilterType = Enum.RaycastFilterType.Exclude
vault_ray_params.RespectCanCollide = true

--- Player wedged on the bottom of a steep rock funnel where straight rays
--- and PS both fail to reach the adjacent ledge nodes: find a nearby ledge
--- node above the player with an intermediate ground step along the way and
--- approach it with two jumps instead of walking into the cliff (or giving
--- up and routing down to the lower level).
const function try_vault_approach(
	start: Vector3,
	waypoints: Waypoints,
	connections: Connections,
	blocked_nodes: { [number]: boolean }?
): (number?, Path?)
	const character = Player.Character
	vault_ray_params.FilterDescendantsInstances = if character then { character } else {}

	const candidates: { { Serial: number, Hd: number } } = {}
	for serial, pos in waypoints do
		if blocked_nodes and blocked_nodes[serial] then
			continue
		end

		const neighbors = connections[serial]
		if not neighbors or next(neighbors) == nil then
			continue
		end

		const dx, dz = pos.X - start.X, pos.Z - start.Z
		const hd = math.sqrt(dx * dx + dz * dz)
		const dy = pos.Y - start.Y
		if hd >= 12 and hd <= 32 and dy >= 10 and dy <= 18 then
			table.insert(candidates, { Serial = serial, Hd = hd })
		end
	end

	table.sort(candidates, function(a, b)
		return a.Hd < b.Hd
	end)

	const max_tries = math.min(#candidates, 24)
	for i = 1, max_tries do
		const serial = candidates[i].Serial
		const pos = waypoints[serial]
		const dx, dz = pos.X - start.X, pos.Z - start.Z
		const hd = candidates[i].Hd
		const dir_x, dir_z = dx / hd, dz / hd
		const d_mid = math.clamp(hd * 0.22, 4.5, 6.5)
		const mx, mz = start.X + dir_x * d_mid, start.Z + dir_z * d_mid

		const hit = workspace:Raycast(Vector3.new(mx, start.Y + 22, mz), Vector3.new(0, -35, 0), vault_ray_params)
		if hit then
			const mid_root_y = hit.Position.Y + 3
			if mid_root_y > start.Y + 3 and mid_root_y < start.Y + 11 and mid_root_y < pos.Y - 3 then
				return serial,
					{
						{ Position = Vector3.new(mx, mid_root_y, mz), Label = "Jump" },
						{ Position = pos, Label = "Jump1", Id = serial },
					}
			end
		end
	end

	return nil, nil
end

-- Route computation --------------------------------------------------------

const function compute_routes(
	start: Vector3,
	destination: Vector3,
	cannon: boolean?,
	jump_shortcuts: boolean?,
	custom_waypoints: Waypoints?,
	custom_connections: Connections?,
	route_count: number,
	banned_edges: BlockedEdges?,
	skip_approach: boolean?
): { Path }
	-- Default to the live config toggles when callers omit them.
	const use_cannon_flag = if cannon ~= nil then cannon == true else StateConfig.cannon == true
	const use_jump_flag = if jump_shortcuts ~= nil then jump_shortcuts == true else StateConfig.jump_shortcuts == true

	if not custom_connections then
		if cannon_enabled ~= use_cannon_flag then
			cannon_enabled = use_cannon_flag
			apply_links(CannonLinks, use_cannon_flag)
		end

		if jump_enabled ~= use_jump_flag then
			jump_enabled = use_jump_flag
			apply_links(JumpLinks, use_jump_flag)
		end
	end

	-- HQ portals (own toggle): each direction enabled only if its toy and
	-- platform actually exist in the live world. Applied outside the cached
	-- flag because availability is re-read per route computation.
	local active_portal_links: Connections? = nil
	if not custom_connections then
		if StateConfig.portals ~= false then
			local subset: Connections = {}
			local any_active = false
			for link_from, edges in PortalLinks do
				const row: { [number]: string? } = {}
				subset[link_from] = row
				for link_to, label in edges do
					local usable = false
					if label == "BluePortal" or label == "RedPortal" then
						const toy_name = if label == "BluePortal" then "Blue Portal" else "Red Portal"
						const toys = workspace:FindFirstChild("Toys")
						const toy = toys and toys:FindFirstChild(toy_name)
						usable = toy ~= nil and toy:FindFirstChild("Platform") ~= nil
					end

					const neighbors = Connections[link_from]
					if neighbors then
						neighbors[link_to] = if usable then label else nil
					end
					if usable then
						row[link_to] = label
						any_active = true
					end
				end
			end
			if any_active then
				active_portal_links = subset
			end
		else
			for link_from, edges in PortalLinks do
				const neighbors = Connections[link_from]
				if neighbors then
					for link_to in edges do
						neighbors[link_to] = nil
					end
				end
			end
		end
	end

	const humanoid = State.Humanoid
	const walk_speed = if humanoid then math.max(humanoid.WalkSpeed, 16) else 24
	-- A portal link is a teleport, not a walked path: route cost is pure
	-- walking steps to the entrance and from the exit plus only the fixed
	-- button/teleport overhead (~3s of running), never the far-side jump
	-- distance. Dijkstra (heuristic = 0) keeps the flat fare admissible.
	const portal_fare = math.clamp(walk_speed * 3, 60, 120)

	const waypoints = custom_waypoints or Waypoints
	const connections = custom_connections or Connections
	local blocked = if not custom_connections then Blocked(EdgeRules, NodeRules) else nil

	if banned_edges and next(banned_edges) and not custom_connections then
		const merged: BlockedEdges = if blocked and blocked.Edges then blocked.Edges else {}
		for from, row in banned_edges do
			local target_row = merged[from]
			if not target_row then
				target_row = {}
				merged[from] = target_row
			end
			for to in row do
				target_row[to] = true
			end
		end

		if blocked then
			blocked.Edges = merged
		else
			blocked = { Edges = merged, Nodes = nil }
		end
	end

	-- stylua: ignore start
	local from, to = FindNodes(start, destination, waypoints, blocked and blocked.Nodes)
	-- Player tucked against a rock/cliff: straight rays to nearby nodes clip
	-- the wall. Fall back to same-level node (strict vertical limit, no ray);
	-- the PS approach below bridges the short gap to it.
	if not from and not custom_connections then
		from = FindNodes(start, nil, waypoints, blocked and blocked.Nodes, nil, false)
	end
	if not from or not to then return {} end
	-- stylua: ignore end

	local via_point: Vector3? = nil
	local approach_points: Path? = nil
	local ps_found = false

	if not custom_connections and route_count > 1 and not skip_approach then
		-- Preferred first segment: a PathfindingService route to the start
		-- node. Same-level candidates first, then any-height candidates
		-- (down a slope to the lower level when the same-level nodes are
		-- across a chasm the navmesh refuses to cross).
		const first_from_ps = from
		local rejected_ps: { [number]: boolean } = {}

		const function try_ps_candidates(max_vertical: number?, tries: number): boolean
			for _ = 1, tries do
				const points = ps_approach(start, from, waypoints[from])
				if points then
					approach_points = points
					return true
				end

				rejected_ps[from] = true

				const blocked_nodes: { [number]: boolean } = {}
				if blocked and blocked.Nodes then
					for serial in blocked.Nodes do
						blocked_nodes[serial] = true
					end
				end
				for serial in rejected_ps do
					blocked_nodes[serial] = true
				end

				const retry_from = FindNodes(
					start,
					destination,
					waypoints,
					blocked_nodes,
					max_vertical,
					if max_vertical then false else nil
				)
				if not retry_from then
					return false
				end
				from = retry_from
			end

			return false
		end

		ps_found = try_ps_candidates(nil, 4)

		if not ps_found then
			ps_found = try_ps_candidates(math.huge, 10)
		end

		if not ps_found then
			from = first_from_ps
			approach_points = nil
		end
	end

	if not custom_connections and not ps_found then
		-- The first segment (player -> start node) is not a mesh edge, so
		-- validate it explicitly: try the nearest same-level nodes in turn
		-- and keep the first one whose approach segment has ground under
		-- it all the way (dense sampling, so narrow chasms and plateau
		-- corners are caught). If the straight approach crosses a gap, a
		-- detour point around the gap (via_point) is inserted instead of
		-- walking to the edge and failing. Falls back to the original
		-- node if nothing qualifies, so this can only improve the
		-- approach, never remove the route.
		const first_from = from
		local rejected: { [number]: boolean } = {}
		local found = false

		for _ = 1, START_NODE_TRIES do
			if segment_ground_ok(start, waypoints[from]) then
				found = true
				break
			end

			const via = find_via_point(start, waypoints[from])
			if via then
				via_point = via
				found = true
				break
			end

			rejected[from] = true

			const blocked_nodes: { [number]: boolean } = {}
			if blocked and blocked.Nodes then
				for serial in blocked.Nodes do
					blocked_nodes[serial] = true
				end
			end
			for serial in rejected do
				blocked_nodes[serial] = true
			end

			const retry_from = FindNodes(start, destination, waypoints, blocked_nodes)
			if not retry_from then
				break
			end
			from = retry_from
		end

		if not found then
			-- Phase 2: every same-level node may be across an uncrossable
			-- gap (chasm to the next plateau). Retry without the vertical
			-- limit and keep the first node reachable by a walkable ground
			-- profile -- e.g. down a slope to the lower level, then along
			-- the mesh from there.
			for _ = 1, START_NODE_TRIES_PHASE2 do
				const blocked_nodes: { [number]: boolean } = {}

				if blocked and blocked.Nodes then
					for serial in blocked.Nodes do
						blocked_nodes[serial] = true
					end
				end

				for serial in rejected do
					blocked_nodes[serial] = true
				end

				-- no start raycast here: nodes below the player's surface
				-- are ray-blocked by that surface even though a walkable
				-- downhill route to them exists (PS checks reachability)
				const retry_from = FindNodes(start, destination, waypoints, blocked_nodes, math.huge, false)
				if not retry_from then
					break
				end

				from = retry_from

				if segment_ground_ok(start, waypoints[from]) then
					found = true
					via_point = nil
					break
				end

				rejected[from] = true
			end
		end

		if not found then
			const vault_from, vault_points =
				try_vault_approach(start, waypoints, connections, blocked and blocked.Nodes)
			if vault_from and vault_points then
				from = vault_from
				approach_points = vault_points
				via_point = nil
				found = true
			end
		end

		if not found then
			from = first_from
			via_point = find_via_point(start, waypoints[from])
		end
	end

	if custom_connections then
		return SearchRoutes(waypoints, connections, from, to, start, destination, nil, blocked, nil, {
			RouteCount = 1,
		})
	end

	const cannon_links = if use_cannon_flag then CannonLinks else nil
	const start_blocked = function(first_pos: Vector3): boolean
		return HasObstacle(start, first_pos)
	end

	const edge_blocked = function(edge_from: number, edge_to: number, label: string): boolean
		if label == "" then
			return edge_risk(edge_from, edge_to, waypoints) < 0
		end
		return false
	end

	-- Penalty (NOT hard block) for jump edges above the player's live jump
	-- height: preferred routes avoid jumps that need boots, while places
	-- reachable ONLY through such a mesh corridor (e.g. Pepper) still get a
	-- route instead of "No path found" + character reset.
	const JUMP_HEIGHT_PENALTY = 450

	const edge_penalty = function(edge_from: number, edge_to: number, label: string): number
		if label == "Jump" or label == "Jump1" then
			const a = waypoints[edge_from]
			const b = waypoints[edge_to]
			if a and b and not JumpReach.CanJump(a, b) then
				return JUMP_HEIGHT_PENALTY + math.max(0, b.Y - a.Y) * 15
			end
			return 0
		end

		if label ~= "" then
			return 0
		end
		return math.max(0, edge_risk(edge_from, edge_to, waypoints))
	end

	local routes =
		SearchRoutes(waypoints, connections, from, to, start, destination, cannon_links, blocked, start_blocked, {
			EdgeBlocked = edge_blocked,
			EdgePenalty = edge_penalty,
			BannedEdges = banned_edges,
			RouteCount = route_count,
			PortalLinks = active_portal_links,
			PortalFare = portal_fare,
			TopologyVersion = links_version,
		})

	-- Validation must never make a trip impossible where the raw mesh had a
	-- route (e.g. a legit glider drop whose edges fail the ground check).
	if #routes == 0 then
		routes =
			SearchRoutes(waypoints, connections, from, to, start, destination, cannon_links, blocked, start_blocked, {
				EdgePenalty = edge_penalty,
				BannedEdges = banned_edges,
				RouteCount = 1,
				PortalLinks = active_portal_links,
				PortalFare = portal_fare,
				TopologyVersion = links_version,
			})
	end

	if approach_points then
		for _, route in routes do
			for i = #approach_points, 1, -1 do
				table.insert(route, 1, approach_points[i])
			end
		end
	end

	if via_point then
		for _, route in routes do
			table.insert(route, 1, { Position = via_point, Label = "" })
		end
	end

	-- Clean each route for execution/drawing: drop consecutive duplicates.
	-- (No corner smoothing: cutting straight between mesh points can cross
	-- obstacles the mesh deliberately routes around.)
	for r = 1, #routes do
		const route = routes[r]
		const cleaned: Path = {}

		for _, point in route do
			const last = cleaned[#cleaned]

			if last and last.Id ~= nil and last.Id == point.Id and last.Position == point.Position then
				continue
			end

			cleaned[#cleaned + 1] = point
		end

		routes[r] = cleaned
	end

	return routes
end

const function GetPath(
	start: Vector3,
	destination: Vector3,
	cannon: boolean?,
	jump_shortcuts: boolean?,
	custom_waypoints: Waypoints?,
	custom_connections: Connections?
): Path?
	return compute_routes(start, destination, cannon, jump_shortcuts, custom_waypoints, custom_connections, 1, nil)[1]
end

--- Up to `route_count` loopless routes ordered by cost (best first, then
--- detours), so execution can fall back to a detour when the best route
--- fails in the live world.
const function GetPathRoutes(
	start: Vector3,
	destination: Vector3,
	cannon: boolean?,
	jump_shortcuts: boolean?,
	custom_waypoints: Waypoints?,
	custom_connections: Connections?,
	banned_edges: BlockedEdges?,
	route_count: number?,
	skip_approach: boolean?
): { Path }
	return compute_routes(
		start,
		destination,
		cannon,
		jump_shortcuts,
		custom_waypoints,
		custom_connections,
		route_count or 3,
		banned_edges,
		skip_approach
	)
end

-- Route execution ----------------------------------------------------------

type WalkResult = {
	Ok: boolean,
	FailIndex: number?,
	Stopped: boolean,
}

const MAX_ATTEMPTS = 4
const JOIN_MAX_DISTANCE_SQ = 30 * 30

const function contains_banned_edge(path: Path, banned_edges: BlockedEdges): boolean
	for i = 2, #path do
		const from = path[i - 1].Id
		const to = path[i].Id
		if from and to then
			const row = banned_edges[from]
			if row and row[to] then
				return true
			end
		end
	end
	return false
end

const function nearest_point_index(path: Path, position: Vector3): (number, number)
	local best_index = 1
	local best_sq = math.huge

	for i, point in path do
		const delta = point.Position - position
		const dist_sq = delta:Dot(delta)
		if dist_sq < best_sq then
			best_sq = dist_sq
			best_index = i
		end
	end

	return best_index, best_sq
end

const function walk_route(
	path: Path,
	from_index: number,
	character: Model,
	humanoid: Humanoid,
	root: BasePart
): WalkResult
	-- Never step back to a point we're already past: if the next point is
	-- closer to the character (horizontally) than the current one and the
	-- current point is nearby, skip straight ahead to it.
	while from_index < #path do
		const current_pos = path[from_index].Position
		const next_pos = path[from_index + 1].Position
		const d_current = DistanceSq(root.Position, current_pos)
		const d_next = DistanceSq(root.Position, next_pos)
		if d_current > 8 * 8 or d_next >= d_current then
			break
		end
		from_index += 1
	end

	for i = from_index, #path do
		if Stopped(humanoid) then
			return { Ok = false, FailIndex = i, Stopped = true }
		end

		const point = path[i]
		const label = point.Label
		const should_jump = label == "Jump" or label == "Jump1"

		if label ~= "" and not should_jump then
			if RunCustomPath(label, point.Position) == false then
				return { Ok = false, FailIndex = i, Stopped = Stopped(humanoid) }
			end
		else
			const target = point.Position
			const start_y = root.Position.Y

			if should_jump then
				if label == "Jump1" and humanoid.WalkSpeed > 55 then
					task.wait(0.1)
				end

				local distance: number

				WaitWhile(function()
					distance = DistanceSq(root.Position, target)
					return distance > 16 and not Stopped(humanoid) and InAir(character, humanoid)
				end, 4)

				if Stopped(humanoid) then
					return { Ok = false, FailIndex = i, Stopped = true }
				end

				if distance > 16 or math.abs(start_y - target.Y) > 2 then
					Jump()
				end
			end

			const next_point = path[i + 1]
			-- time budget ~2.5x a clean walk at current speed (+1.5s slack);
			-- combined with the progress watchdog in WalkTo this bounds a
			-- failed segment to a few seconds instead of stalling forever
			const dx, dz = target.X - root.Position.X, target.Z - root.Position.Z
			const expected = math.sqrt(dx * dx + dz * dz) / math.max(humanoid.WalkSpeed, 12)
			const budget = math.clamp(expected * 2.5 + 1.5, 2, 7)
			if
				not WalkTo(humanoid, root, target, 4, false, next_point and next_point.Position, start_y, nil, budget)
			then
				return { Ok = false, FailIndex = i, Stopped = Stopped(humanoid) }
			end
		end
	end

	return { Ok = true, FailIndex = nil, Stopped = false }
end

--- Walk a list of candidate routes to `destination` best-first. On a failed
--- segment the failed edge is banned for this call, the next precomputed
--- detour that avoids it and joins near the current position is tried, and
--- only when no detour applies are routes recomputed from here.
const function execute_routes(
	initial_routes: { Path },
	destination: Vector3,
	allow_recompute: boolean,
	character: Model,
	humanoid: Humanoid,
	root: BasePart
): boolean
	const draw_route = if _G.dev and StateConfig.dev_draw_paths
		then require("@s/movement/pathfinding/draw_route")
		else nil

	local routes = initial_routes
	local banned_edges: BlockedEdges = {}
	local overlay = nil
	local success = false
	local route_index = 1
	local join_index = 1
	local attempts = 0

	while attempts < MAX_ATTEMPTS do
		attempts += 1
		const path = routes[route_index]
		if not path then
			break
		end

		if draw_route then
			if overlay then
				draw_route.Clear(overlay)
			end
			overlay = draw_route.Draw(root.Position, path)
		end

		const result = walk_route(path, join_index, character, humanoid, root)
		humanoid:Move(Vector3.zero, false)

		if result.Ok then
			success = true
			break
		end

		if result.Stopped or Stopped(humanoid) then
			break
		end

		const fail_index = result.FailIndex
		if fail_index then
			const failed_point = path[fail_index]
			const previous_point = path[fail_index - 1]
			if previous_point and previous_point.Id and failed_point and failed_point.Id then
				local row = banned_edges[previous_point.Id]
				if not row then
					row = {}
					banned_edges[previous_point.Id] = row
				end
				row[failed_point.Id] = true
			end
		end

		if not allow_recompute then
			break
		end

		if fail_index and fail_index >= #path then
			-- the failing point is the final destination itself: every
			-- candidate route ends with this exact segment, so detours
			-- and recomputes would just repeat it
			break
		end

		local next_route: Path? = nil
		local next_join = 1

		for i = route_index + 1, #routes do
			const candidate = routes[i]
			if contains_banned_edge(candidate, banned_edges) then
				continue
			end

			local join, join_sq = nearest_point_index(candidate, root.Position)
			if join_sq <= JOIN_MAX_DISTANCE_SQ then
				-- join at the next point when we're already closer to it than
				-- to the nearest one (don't backtrack to the join point)
				if join < #candidate and DistanceSq(root.Position, candidate[join + 1].Position) < join_sq then
					join += 1
				end
				next_route = candidate
				next_join = join
				route_index = i
				break
			end
		end

		if next_route then
			join_index = next_join
			continue
		end

		-- Recompute from the live position over the mesh directly: the
		-- character is already on a walkable surface, so no PS approach
		-- probing (which would stall movement while ComputeAsync runs).
		routes = GetPathRoutes(
			root.Position,
			destination,
			StateConfig.cannon,
			StateConfig.jump_shortcuts,
			nil,
			nil,
			banned_edges,
			2,
			true
		)
		route_index = 1
		join_index = 1

		if #routes == 0 then
			break
		end
	end

	humanoid:Move(Vector3.zero, false)

	if draw_route then
		draw_route.Clear(overlay)
	end
	return success
end

const function Pathfind(waypoint: Vector3, name: string?, waypoints: Path?): boolean
	const character = State.Character
	const humanoid = State.Humanoid
	const root = State.Root

	-- stylua: ignore start
	Walk.WaitUntilLanded(character, humanoid)
	if Stopped(humanoid) then return false end
	-- stylua: ignore end

	if waypoints then
		return execute_routes({ waypoints }, waypoint, false, character, humanoid, root)
	end

	const routes = GetPathRoutes(root.Position, waypoint, StateConfig.cannon, StateConfig.jump_shortcuts)

	if #routes == 0 then
		const notify = assert(State.Notify)
		notify("No path found", name or "<no name>", { Type = "error" })

		if DistanceSq(root.Position, Player.SpawnPos.Value.Position) > 81 then
			humanoid.Health = 0
			Player.CharacterAdded:Wait()
		end

		task.wait(1)
		return false
	end

	-- routes[1] is already ONE continuous whole-graph route (A* + Yen over
	-- the full mesh, with the PS first-segment approach prepended to every
	-- candidate). Re-planning sub-legs from scratch used to drop that PS
	-- approach and snap leg 1 back to a plateau node across the chasm, so
	-- execute the full routes directly and walk them without pauses.
	return execute_routes(routes, waypoint, true, character, humanoid, root)
end

if _G.dev then
	_G.AtlasPathfinding = {
		GetPath = GetPath,
		GetPathRoutes = GetPathRoutes,
		Pathfind = Pathfind,
		ResetContext = function()
			State.Context.Cancelled = nil
			State.Context.Cancelled2 = nil
		end,
		EdgeRisk = function(from_serial: number, to_serial: number): number
			return edge_risk(from_serial, to_serial, Waypoints)
		end,
		SegmentGroundOk = function(from_pos: Vector3, to_pos: Vector3): boolean
			return segment_ground_ok(from_pos, to_pos)
		end,
		PsApproach = function(from_pos: Vector3, serial: number, to_pos: Vector3)
			return ps_approach(from_pos, serial, to_pos)
		end,
		FindNode = function(
			pos: Vector3,
			max_vertical: number?,
			raycast: boolean?,
			blocked_nodes: { [number]: boolean }?
		)
			return FindNodes(pos, nil, Waypoints, blocked_nodes, max_vertical, raycast)
		end,
		CanJump = function(from_pos: Vector3, to_pos: Vector3): boolean
			return JumpReach.CanJump(from_pos, to_pos)
		end,
		MaxJumpHeight = function(): number
			return JumpReach.MaxJumpHeight()
		end,
	}
end

return {
	GetPath = GetPath,
	GetPathRoutes = GetPathRoutes,
	Pathfind = Pathfind,
}
