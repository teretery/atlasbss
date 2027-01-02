const State = require("@s/state")
const RunService = game:GetService("RunService")
const Heartbeat = RunService.Heartbeat

const UseToy = require("@s/movement/pathfinding/paths/toys")
const Stopped = require("@s/movement/walk").Stopped

const SLING_POS_FALLBACK = Vector3.new(78.82, 20, 148.17)

--- Shoot Blue Cannon and drop onto the 10-zone Slingshot platform instead
--- of flying to its default landing node 714 far past the slingshot. Once
--- above the platform (the flight arc passes directly overhead at ~1.3s),
--- horizontal velocity is damped so the character falls straight onto the
--- slingshot circle, where the next Slingshot step fires immediately.
return function(_target: Vector3): boolean
	const h = State.Humanoid
	const root = State.Root
	if not h or not root then
		return false
	end

	const toy = workspace.Toys and workspace.Toys:FindFirstChild("Slingshot")
	local sling_pos = SLING_POS_FALLBACK
	if toy then
		local platform = toy:FindFirstChild("Platform")
		if platform and platform:IsA("BasePart") then
			sling_pos = platform.Position
		end
	end

	if not UseToy("Blue Cannon") then
		return false
	end

	local elapsed = 0
	local braking = false
	while elapsed < 5 and not Stopped(h) do
		const dt = Heartbeat:Wait()
		elapsed += dt

		const pos = root.Position
		const dx = sling_pos.X - pos.X
		const dz = sling_pos.Z - pos.Z
		const hd = math.sqrt(dx * dx + dz * dz)

		if hd < 14 then
			braking = true
		end

		if braking then
			const v = root.AssemblyLinearVelocity
			root.AssemblyLinearVelocity = Vector3.new(math.clamp(dx * 10, -45, 45), v.Y, math.clamp(dz * 10, -45, 45))

			if h.FloorMaterial ~= Enum.Material.Air and pos.Y < sling_pos.Y + 8 and hd < 4 then
				return true
			end
		end
	end

	-- Timed out above/near the platform: fail cleanly so route fallback runs.
	return false
end
