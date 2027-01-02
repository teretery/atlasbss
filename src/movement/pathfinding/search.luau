const Types = require("@s/types")

type SearchNode = {
	Serial: number,
	Cost: number,
	Heuristic: number,
	Priority: number,
	Index: number,
	Parent: number?,
	Label: string,
}

type SearchNodes = { [number]: SearchNode? }
type BlockedEdges = { [number]: { [number]: boolean? } }
type BlockedNodes = { [number]: boolean? }

export type SearchOptions = {
	EdgeBlocked: ((number, number, string) -> boolean)?,
	EdgePenalty: ((number, number, string) -> number)?,
	BannedEdges: BlockedEdges?,
	BannedNodes: BlockedNodes?,
	RouteCount: number?,
	PortalLinks: Types.Connections?,
	PortalFare: number?,
	TopologyVersion: number?,
}

type RouteResult = {
	Serials: { number },
	Labels: { [number]: string },
	Cost: number,
	Key: string?,
}

type CostContext = {
	Waypoints: Types.Waypoints,
	DiscountedLinks: Types.Connections?,
	PortalLinks: Types.Connections?,
	PortalFare: number,
	EdgePenalty: ((number, number, string) -> number)?,
}

type SearchContext = {
	BlockedEdges: BlockedEdges?,
	BlockedNodes: BlockedNodes?,
	BannedEdges: BlockedEdges?,
	ExtraBannedEdges: BlockedEdges?,
	BannedNodes: BlockedNodes?,
	EdgeBlocked: ((number, number, string) -> boolean)?,
	EdgePenalty: ((number, number, string) -> number)?,
	DiscountedLinks: Types.Connections?,
	PortalLinks: Types.Connections?,
	PortalFare: number,
	Goal: Vector3,
	HeuristicMap: { [number]: number }?,
}

const function comes_before(a: SearchNode, b: SearchNode): boolean
	return a.Priority < b.Priority or (a.Priority == b.Priority and a.Serial < b.Serial)
end

const function move_up(open_set: { SearchNode }, node: SearchNode)
	local index = node.Index

	while index > 1 do
		const parent_index = math.floor(index / 2)
		const parent = open_set[parent_index]

		if not comes_before(node, parent) then
			break
		end

		open_set[index] = parent
		parent.Index = index
		index = parent_index
	end

	open_set[index] = node
	node.Index = index
end

const function take_next(open_set: { SearchNode }): SearchNode
	const first = open_set[1]
	const last = table.remove(open_set)
	const size = #open_set

	if size > 0 and last then
		local index = 1

		while index * 2 <= size do
			local child = index * 2
			if child < size and comes_before(open_set[child + 1], open_set[child]) then
				child += 1
			end

			-- stylua: ignore start
			const node = open_set[child]
			if not comes_before(node, last) then break end
			-- stylua: ignore end

			open_set[index] = node
			node.Index = index
			index = child
		end

		open_set[index] = last
		last.Index = index
	end

	return first
end

--- Edge cost is not just length ("Google Maps" principle): plain edges that
--- leap long distances, climb steeply, or drop sharply are penalised so the
--- search prefers grounded routes along the mesh. Custom-label edges
--- (Jump/Drop/cannon/toys) keep plain length because the vertical/air
--- movement is exactly what their handler performs. Cannon shortcuts on
--- long trips get a flat fare instead of distance.
const function edge_cost(ctx: CostContext, from: number, to: number, label: string): number
	const waypoints = ctx.Waypoints
	const position = waypoints[from]
	const target = waypoints[to]

	if not position or not target then
		return math.huge
	end

	const links = ctx.DiscountedLinks
	if links then
		const shortcuts = links[from]
		if shortcuts and shortcuts[to] == label then
			return 12
		end
	end

	-- Portal fare is a time-equivalent walking cost (press + teleport +
	-- settle overhead), NOT the 3D span across the map: A*/Dijkstra then
	-- picks the portal only when the whole trip through it beats walking.
	const plinks = ctx.PortalLinks
	if plinks then
		const shortcuts = plinks[from]
		if shortcuts and shortcuts[to] == label then
			return ctx.PortalFare
		end
	end

	const delta = target - position
	const length = delta.Magnitude

	if label ~= "" then
		-- Jump labels get an optional height-reachability penalty so routes
		-- prefer jumps the player can actually land without boots, yet still
		-- exist when the mesh's only corridor requires a borderline jump.
		if ctx.EdgePenalty and (label == "Jump" or label == "Jump1") then
			return length + math.max(0, ctx.EdgePenalty(from, to, label))
		end
		return length
	end

	local cost = length
	const dy = delta.Y

	if dy > 0 then
		cost += dy * 3
	elseif dy < 0 then
		cost += -dy * 1.5
	end

	if length > 24 then
		cost += (length - 24) * 2
	end

	-- Live-world risk penalty (cliff-edge hugging, drops over gaps, ...):
	-- such edges stay usable as a last resort but are only chosen when no
	-- grounded alternative exists.
	if ctx.EdgePenalty then
		const penalty = ctx.EdgePenalty(from, to, label)
		if penalty < 0 then
			return math.huge
		end
		cost += penalty
	end

	return cost
end

const function is_edge_banned(edges: BlockedEdges?, from: number, to: number): boolean
	const row = if edges then edges[from] else nil
	return row ~= nil and row[to] == true
end

-- Reverse adjacency per connections table, built once per session.
local reverse_adj_cache: { [any]: { [number]: { [number]: string } } } = {}

type HMapEntry = {
	Map: { [number]: number },
	TopologyVersion: number,
	DiscountedLinks: Types.Connections?,
	HasPortals: boolean,
	PortalFare: number,
}
const HMAP_CACHE_MAX = 16
local hmap_cache: { [number]: HMapEntry } = {}
local hmap_order: { number } = {}

const function build_goal_heuristic(
	waypoints: Types.Waypoints,
	connections: Types.Connections,
	goal_serial: number,
	blocked_edges: BlockedEdges?,
	blocked_nodes: BlockedNodes?,
	cost_ctx: CostContext
): { [number]: number }?
	-- Exact minimum mesh cost to the goal ignoring temporary spur bans:
	-- admissible AND consistent for every A* spur search, replacing costly
	-- whole-graph Dijkstra runs (heuristic = 0) with near-straight A*.
	local rev = reverse_adj_cache[connections]
	if not rev then
		local built: { [number]: { [number]: string } } = {}
		for from, neighbors in connections do
			for to, label in neighbors do
				local row = built[to]
				if not row then
					row = {}
					built[to] = row
				end
				row[from] = label or ""
			end
		end
		reverse_adj_cache[connections] = built
		rev = built
	end

	local dist: { [number]: number } = { [goal_serial] = 0 }
	local settled: { [number]: boolean } = {}
	-- parallel arrays binary heap (avoids per-node table allocations)
	const heap_id: { number } = { goal_serial }
	const heap_cost: { number } = { 0 }
	local size = 1

	while size > 0 do
		const current_id = heap_id[1]
		const current_cost = heap_cost[1]
		const last_id = heap_id[size]
		const last_cost = heap_cost[size]
		heap_id[size] = nil
		heap_cost[size] = nil
		size -= 1

		if size > 0 then
			local i = 1
			while true do
				local child = i * 2
				if child > size then
					break
				end
				if child < size and heap_cost[child + 1] < heap_cost[child] then
					child += 1
				end
				if heap_cost[child] >= last_cost then
					break
				end
				heap_id[i] = heap_id[child]
				heap_cost[i] = heap_cost[child]
				i = child
			end
			heap_id[i] = last_id
			heap_cost[i] = last_cost
		end

		if settled[current_id] then
			continue
		end
		settled[current_id] = true

		const incoming = rev and rev[current_id]
		if not incoming then
			continue
		end

		for from, label in incoming do
			if not settled[from] and not (blocked_nodes and blocked_nodes[from]) then
				local blocked = false
				const brow = blocked_edges and blocked_edges[from]
				if brow and brow[current_id] then
					blocked = true
				end

				if not blocked then
					const step_cost = edge_cost(cost_ctx, from, current_id, label)
					if step_cost < math.huge then
						local old = dist[from]
						const nd = current_cost + step_cost
						if old == nil or nd < old then
							dist[from] = nd
							size += 1
							local j = size
							while j > 1 do
								const parent = j // 2
								if heap_cost[parent] <= nd then
									break
								end
								heap_id[j] = heap_id[parent]
								heap_cost[j] = heap_cost[parent]
								j = parent
							end
							heap_id[j] = from
							heap_cost[j] = nd
						end
					end
				end
			end
		end
	end

	return dist
end

const function astar(
	waypoints: Types.Waypoints,
	connections: Types.Connections,
	start_serial: number,
	goal_serial: number,
	ctx: SearchContext
): RouteResult?
	const blocked_edges = ctx.BlockedEdges
	const blocked_nodes = ctx.BlockedNodes
	const banned_edges = ctx.BannedEdges
	const banned_nodes = ctx.BannedNodes

	if
		(blocked_nodes and blocked_nodes[start_serial])
		or (blocked_nodes and blocked_nodes[goal_serial])
		or (banned_nodes and banned_nodes[start_serial])
		or (banned_nodes and banned_nodes[goal_serial])
	then
		return nil
	end

	const cost_ctx: CostContext = {
		Waypoints = waypoints,
		DiscountedLinks = ctx.DiscountedLinks,
		PortalLinks = ctx.PortalLinks,
		PortalFare = ctx.PortalFare,
		EdgePenalty = ctx.EdgePenalty,
	}
	const goal = waypoints[goal_serial]
	-- Flat-fare shortcut edges break Euclidean admissibility; use the exact
	-- reverse-computed goal distances when available, Euclidean otherwise.
	const heuristic_map = ctx.HeuristicMap
	const discounted = heuristic_map == nil and (ctx.DiscountedLinks ~= nil or ctx.PortalLinks ~= nil)

	if heuristic_map and not heuristic_map[start_serial] then
		return nil
	end

	const start_h = if heuristic_map then heuristic_map[start_serial] else 0
	const first: SearchNode = {
		Serial = start_serial,
		Cost = 0,
		Heuristic = start_h,
		Priority = start_h,
		Index = 1,
		Label = "",
	}

	const open_set = { first }
	const nodes: SearchNodes = { [start_serial] = first }
	const extra_banned = ctx.ExtraBannedEdges

	while #open_set > 0 do
		const current = take_next(open_set)
		const serial = current.Serial

		if serial == goal_serial then
			const serials: { number } = {}
			const labels: { [number]: string } = {}
			local node: SearchNode? = current

			while node do
				serials[#serials + 1] = node.Serial
				if node.Parent then
					labels[node.Serial] = node.Label
				end
				node = if node.Parent then nodes[node.Parent] else nil
			end

			const count = #serials
			for i = 1, math.floor(count / 2) do
				const j = count - i + 1
				serials[i], serials[j] = serials[j], serials[i]
			end

			return { Serials = serials, Labels = labels, Cost = current.Cost }
		end

		current.Index = 0
		const neighbors = connections[serial]

		if not neighbors then
			continue
		end

		for neighbor, label in neighbors do
			if
				is_edge_banned(blocked_edges, serial, neighbor)
				or is_edge_banned(banned_edges, serial, neighbor)
				or (extra_banned ~= nil and is_edge_banned(extra_banned, serial, neighbor))
				or (blocked_nodes and blocked_nodes[neighbor])
				or (banned_nodes and banned_nodes[neighbor])
			then
				continue
			end

			local h_value: number? = nil
			if heuristic_map then
				h_value = heuristic_map[neighbor]
				if not h_value then
					continue
				end
			end

			const known = nodes[neighbor]
			const target = waypoints[neighbor]

			if (known and known.Index == 0) or not target then
				continue
			end

			if ctx.EdgeBlocked and ctx.EdgeBlocked(serial, neighbor, label) then
				continue
			end

			const cost = current.Cost + edge_cost(cost_ctx, serial, neighbor, label)

			if known then
				if cost >= known.Cost then
					continue
				end

				known.Cost = cost
				known.Priority = cost + known.Heuristic
				known.Parent = serial
				known.Label = label
				move_up(open_set, known)
			else
				local heuristic: number
				if h_value then
					heuristic = h_value
				elseif discounted then
					heuristic = 0
				else
					heuristic = (target - goal).Magnitude
				end

				const node: SearchNode = {
					Serial = neighbor,
					Cost = cost,
					Heuristic = heuristic,
					Priority = cost + heuristic,
					Index = #open_set + 1,
					Parent = serial,
					Label = label,
				}

				nodes[neighbor] = node
				move_up(open_set, node)
			end
		end
	end

	return nil
end

const function build_path(
	route: RouteResult,
	waypoints: Types.Waypoints,
	start_serial: number,
	goal_serial: number,
	destination: Vector3,
	start_blocked: ((Vector3) -> boolean)?
): Types.Path
	const path: Types.Path = {}
	const serials = route.Serials

	for i = 2, #serials do
		const serial = serials[i]
		path[#path + 1] = {
			Position = waypoints[serial],
			Label = route.Labels[serial] or "",
			Id = serial,
		}
	end

	path[#path + 1] = {
		Position = destination,
		Label = "",
		Id = goal_serial,
	}

	const first = path[1]
	if first and (first.Label ~= "" or (start_blocked and start_blocked(first.Position))) then
		path[1] = {
			Position = waypoints[start_serial],
			Label = "",
			Id = start_serial,
		}
		table.insert(path, 2, first)
	end

	return path
end

const function route_key(serials: { number }): string
	return table.concat(serials, ",")
end

--- Yen's algorithm: K shortest loopless routes ordered by cost, so the
--- caller holds a primary route plus detours. All spur searches share the
--- caller's EdgeBlocked callback (which is expected to cache raycasts).
const function search_routes(
	waypoints: Types.Waypoints,
	connections: Types.Connections,
	start_serial: number,
	goal_serial: number,
	start: Vector3,
	destination: Vector3,
	cannon_links: Types.Connections?,
	blocked: Types.Blocked?,
	start_blocked: ((Vector3) -> boolean)?,
	options: SearchOptions?
): { Types.Path }
	const blocked_edges = if blocked then blocked.Edges else nil
	const blocked_nodes = if blocked then blocked.Nodes else nil
	const opts: SearchOptions = options or {}

	const discounted_links = if cannon_links
			and next(cannon_links)
			and (destination - start).Magnitude >= 300
		then cannon_links
		else nil
	const portal_links = if opts.PortalLinks and next(opts.PortalLinks) then opts.PortalLinks else nil
	const portal_fare = opts.PortalFare or 120

	const results: { RouteResult } = {}
	const result_keys: { [string]: boolean? } = {}
	const candidates: { RouteResult } = {}
	const candidate_keys: { [string]: boolean? } = {}

	const base_ctx: SearchContext = {
		BlockedEdges = blocked_edges,
		BlockedNodes = blocked_nodes,
		BannedEdges = opts.BannedEdges,
		BannedNodes = nil,
		EdgeBlocked = opts.EdgeBlocked,
		EdgePenalty = opts.EdgePenalty,
		DiscountedLinks = discounted_links,
		PortalLinks = portal_links,
		PortalFare = portal_fare,
		Goal = waypoints[goal_serial],
	}

	const route_count = math.max(1, opts.RouteCount or 1)
	local heuristic_map: { [number]: number }? = nil
	if route_count > 1 and (discounted_links or portal_links) then
		-- Exact goal cost-to-go shared by every spur A*: replaces flat-fare
		-- whole-graph Dijkstra expansions with tightly guided A*. Cached per
		-- goal and invalidated on any link-topology or portal-fare change.
		const topo_version = opts.TopologyVersion or 0
		const cached = hmap_cache[goal_serial]
		if
			cached
			and cached.TopologyVersion == topo_version
			and cached.DiscountedLinks == discounted_links
			and cached.HasPortals == (portal_links ~= nil)
			and cached.PortalFare == portal_fare
		then
			heuristic_map = cached.Map
		else
			const h_ctx: CostContext = {
				Waypoints = waypoints,
				DiscountedLinks = discounted_links,
				PortalLinks = portal_links,
				PortalFare = portal_fare,
				EdgePenalty = opts.EdgePenalty,
			}
			const built_map =
				build_goal_heuristic(waypoints, connections, goal_serial, blocked_edges, blocked_nodes, h_ctx)
			if built_map then
				heuristic_map = built_map
				if not hmap_cache[goal_serial] then
					table.insert(hmap_order, goal_serial)
					if #hmap_order > HMAP_CACHE_MAX then
						local evict = table.remove(hmap_order, 1)
						if evict then
							hmap_cache[evict] = nil
						end
					end
				end
				hmap_cache[goal_serial] = {
					Map = built_map,
					TopologyVersion = topo_version,
					DiscountedLinks = discounted_links,
					HasPortals = portal_links ~= nil,
					PortalFare = portal_fare,
				}
			end
		end
		base_ctx.HeuristicMap = heuristic_map
	end

	const first = astar(waypoints, connections, start_serial, goal_serial, base_ctx)
	if not first then
		return {}
	end

	table.insert(results, first)
	result_keys[route_key(first.Serials)] = true

	const cost_ctx: CostContext = {
		Waypoints = waypoints,
		DiscountedLinks = discounted_links,
		PortalLinks = portal_links,
		PortalFare = portal_fare,
		EdgePenalty = opts.EdgePenalty,
	}

	while #results < route_count do
		const previous = results[#results]
		const serials = previous.Serials

		-- prefix costs along the previous route, for candidate totals
		const prefix: { number } = { 0 }
		for i = 2, #serials do
			const from = serials[i - 1]
			const to = serials[i]
			prefix[i] = prefix[i - 1] + edge_cost(cost_ctx, from, to, previous.Labels[to] or "")
		end

		-- Cheapest candidate already in the Yen pool (exact pruning: any spur
		-- whose root-prefix cost is >= best_pool_cost cannot yield a candidate
		-- cheaper than the pool minimum, and prefix costs strictly grow).
		local best_pool_cost = math.huge
		for _, c in candidates do
			if c.Cost < best_pool_cost then
				best_pool_cost = c.Cost
			end
		end

		for spur_i = 1, #serials - 1 do
			if best_pool_cost < math.huge and prefix[spur_i] >= best_pool_cost then
				break
			end

			const spur = serials[spur_i]

			-- ban the edge each accepted route takes out of the spur node,
			-- and every root node except the spur node itself
			const banned_edges: BlockedEdges = {}
			for _, route in results do
				const route_serials = route.Serials
				if #route_serials > spur_i then
					local matches = true
					for i = 1, spur_i do
						if route_serials[i] ~= serials[i] then
							matches = false
							break
						end
					end

					if matches then
						const from = route_serials[spur_i]
						const to = route_serials[spur_i + 1]
						local row = banned_edges[from]
						if not row then
							row = {}
							banned_edges[from] = row
						end
						row[to] = true
					end
				end
			end

			const banned_nodes: BlockedNodes = {}
			for i = 1, spur_i - 1 do
				banned_nodes[serials[i]] = true
			end

			const spur_ctx: SearchContext = {
				BlockedEdges = blocked_edges,
				BlockedNodes = blocked_nodes,
				BannedEdges = banned_edges,
				ExtraBannedEdges = opts.BannedEdges,
				BannedNodes = banned_nodes,
				EdgeBlocked = opts.EdgeBlocked,
				EdgePenalty = opts.EdgePenalty,
				DiscountedLinks = discounted_links,
				PortalLinks = portal_links,
				PortalFare = portal_fare,
				Goal = waypoints[goal_serial],
				HeuristicMap = heuristic_map,
			}

			-- opts.BannedEdges is enforced inside A* via ExtraBannedEdges so
			-- detours avoiding banned edges are still found, without a
			-- post-filter that discards the whole spur result.
			const spur_result = astar(waypoints, connections, spur, goal_serial, spur_ctx)
			if not spur_result then
				continue
			end

			const total_serials: { number } = {}
			const total_labels: { [number]: string } = {}

			for i = 1, spur_i do
				const serial = serials[i]
				total_serials[#total_serials + 1] = serial
				if i > 1 then
					total_labels[serial] = previous.Labels[serial] or ""
				end
			end

			for i = 2, #spur_result.Serials do
				const serial = spur_result.Serials[i]
				total_serials[#total_serials + 1] = serial
				total_labels[serial] = spur_result.Labels[serial] or ""
			end

			const key = route_key(total_serials)
			if not result_keys[key] and not candidate_keys[key] then
				candidate_keys[key] = true
				local total_cost = prefix[spur_i] + spur_result.Cost
				table.insert(candidates, {
					Serials = total_serials,
					Labels = total_labels,
					Cost = total_cost,
					Key = key,
				})
				if total_cost < best_pool_cost then
					best_pool_cost = total_cost
				end
			end
		end

		if #candidates == 0 then
			break
		end

		local best_i = 1
		for i = 2, #candidates do
			if candidates[i].Cost < candidates[best_i].Cost then
				best_i = i
			end
		end

		const best = candidates[best_i]
		table.remove(candidates, best_i)
		const best_key = best.Key or route_key(best.Serials)
		candidate_keys[best_key] = nil
		table.insert(results, best)
		result_keys[best_key] = true
	end

	const paths: { Types.Path } = {}
	for _, route in results do
		paths[#paths + 1] = build_path(route, waypoints, start_serial, goal_serial, destination, start_blocked)
	end

	return paths
end

return {
	SearchRoutes = search_routes,
	Search = function(
		waypoints: Types.Waypoints,
		connections: Types.Connections,
		start_serial: number,
		goal_serial: number,
		start: Vector3,
		destination: Vector3,
		cannon_links: Types.Connections?,
		blocked: Types.Blocked?,
		start_blocked: ((Vector3) -> boolean)?
	): Types.Path?
		const paths = search_routes(
			waypoints,
			connections,
			start_serial,
			goal_serial,
			start,
			destination,
			cannon_links,
			blocked,
			start_blocked,
			{ RouteCount = 1 }
		)
		return paths[1]
	end,
}
