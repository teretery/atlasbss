const State = require("@s/state")
const Player = require("@s/services").LocalPlayer
const RunService = game:GetService("RunService")
const Heartbeat = RunService.Heartbeat

const Button = require("@s/remotes").Button
const Walk = require("@s/movement/walk")
const WalkTo = Walk.WalkTo
const Stopped = Walk.Stopped

--- Use an HQ portal toy and confirm the character actually teleported to
--- the far side (near `target`, the exit mesh node). Portals work under
--- normal conditions; success is proven by the button response and the
--- position change, never assumed after a fixed sleep.
return function(toy_name: string, target: Vector3): boolean
	const h = State.Humanoid
	const root = State.Root
	if not h or not root then
		return false
	end

	const toy = workspace.Toys and workspace.Toys:FindFirstChild(toy_name)
	local platform_part: BasePart? = nil
	if toy then
		local platform = toy:FindFirstChild("Platform")
		if platform and platform:IsA("BasePart") then
			platform_part = platform
		elseif platform then
			platform_part = platform:FindFirstChildWhichIsA("BasePart", true)
		end
	end

	if not toy or not platform_part then
		return false
	end

	const platform_pos = platform_part.Position

	-- Already standing near the exit (e.g. previous attempt teleported us).
	local d_exit = root.Position - target
	if (d_exit.X * d_exit.X + d_exit.Z * d_exit.Z) < 40 * 40 then
		return true
	end

	-- Walk onto the portal circle (horizontal reach; platform height offset is ~3 studs).
	if not WalkTo(h, root, platform_pos, 4, false, nil, nil, nil, 8) then
		return false
	end

	const _text, color = Button("Toys", true, Player, toy)
	if color == "Red" or Stopped(h) then
		return false
	end

	Button("Toys", nil, Player, toy)

	-- Confirm the teleport really happened instead of blindly sleeping 1s.
	local elapsed = 0
	while elapsed < 4 and not Stopped(h) do
		const pos = root.Position
		const dx_exit = pos.X - target.X
		const dz_exit = pos.Z - target.Z
		const dx_plat = pos.X - platform_pos.X
		const dz_plat = pos.Z - platform_pos.Z

		if (dx_exit * dx_exit + dz_exit * dz_exit) < 40 * 40 or (dx_plat * dx_plat + dz_plat * dz_plat) > 150 * 150 then
			return true
		end

		const dt = Heartbeat:Wait()
		elapsed += dt
	end

	return false
end
