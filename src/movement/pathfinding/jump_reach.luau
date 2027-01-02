const State = require("@s/state")

-- Labels whose reachability depends on the player's live jump stats.
const JUMP_LABELS: { [string]: boolean } = {
	Jump = true,
	Jump1 = true,
}

const function gravity(): number
	local g = workspace.Gravity
	if not g or g <= 0 then
		g = 192.5
	end
	return g
end

--- Theoretical apex height (studs) of a single jump from standstill.
const function max_jump_height(humanoid: Humanoid?): number
	humanoid = humanoid or State.Humanoid
	if not humanoid then
		return 0
	end

	const g = gravity()
	if humanoid.UseJumpPower == false and humanoid.JumpHeight and humanoid.JumpHeight > 0 then
		return humanoid.JumpHeight
	end

	const jp = humanoid.JumpPower or 0
	return (jp * jp) / (2 * g)
end

--- Can the player realistically jump from `from_pos` onto `to_pos` with
--- current JumpPower / gravity / WalkSpeed (i.e. without boots they cannot)?
--- Checks both the apex margin needed to land feet on the ledge and the
--- ballistic height when crossing the horizontal span at running speed.
const function can_jump(from_pos: Vector3, to_pos: Vector3, humanoid: Humanoid?): boolean
	humanoid = humanoid or State.Humanoid
	if not humanoid then
		return true
	end

	const dx = to_pos.X - from_pos.X
	const dz = to_pos.Z - from_pos.Z
	const horizontal = math.sqrt(dx * dx + dz * dz)
	const dy = to_pos.Y - from_pos.Y

	const g = gravity()
	local v0: number
	if humanoid.UseJumpPower == false and humanoid.JumpHeight and humanoid.JumpHeight > 0 then
		v0 = math.sqrt(2 * g * humanoid.JumpHeight)
	else
		v0 = math.max(humanoid.JumpPower or 0, 0)
	end

	if v0 <= 0 then
		return dy <= 0
	end

	-- Big drops / glides don't depend on jump apex.
	if dy < -2 then
		return true
	end

	local speed = humanoid.WalkSpeed or 16
	if speed < 12 then
		speed = 12
	end

	-- Ledge landing margin: apex must clear the ledge surface. Horizontal
	-- span is measured between node centers while the physical ledge lip is
	-- several studs closer, so only reject absurdly wide spans here.
	if dy > 0 and dy > max_jump_height(humanoid) - 0.2 then
		return false
	end

	const disc = v0 * v0 - 2 * g * math.max(dy, 0)
	if disc <= 0 then
		return horizontal < 6
	end

	const t2 = (v0 + math.sqrt(disc)) / g
	return horizontal <= speed * t2 * 2
end

const function is_jump_label(label: string): boolean
	return JUMP_LABELS[label] == true
end

return {
	CanJump = can_jump,
	MaxJumpHeight = max_jump_height,
	IsJumpLabel = is_jump_label,
}
