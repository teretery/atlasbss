-- Copyright (C) 2026 Chris12089
-- SPDX-License-Identifier: AGPL-3.0-only

while not game:IsLoaded() do
	task.wait()
end

const Services = require("@s/services")
const Player = Services.LocalPlayer

Services.WaitWhile(function()
	const gui = Player.PlayerGui:FindFirstChild("LoadingScreenGui")
	const message = if gui then gui:FindFirstChild("LoadingMessage") else nil
	return not message or message:IsA("GuiObject") and message.Visible
end, 10)

-- stylua: ignore
if _G.loading then return end
_G.loading = true

local chunk_arg = ...
local url_config: string? = nil
if type(chunk_arg) == "string" then
	url_config = chunk_arg
elseif type(chunk_arg) == "table" then
	const t = chunk_arg :: { [string]: unknown }
	if type(t.config) == "string" then
		url_config = t.config
	elseif type(t.config_url) == "string" then
		url_config = t.config_url
	end
end

local autoload_err: string?
const ok, initialized = xpcall(function()
	if not require("@s/checks/executor_support")() then
		return false
	end

	--this also loads other config actions
	const LibraryConfigActions = require("@s/ui_config_actions")
	require("@s/movement/field").Load()

	const ConfigSchema = require("@s/ui_schema")
	const Config = require("@s/core/config")
	Config.GenerateDefaults(ConfigSchema)
	Config.GenerateDefaults(require("@s/ui_modals").Schemas)

	const LoadConfig = require("@s/features/config/files").LoadConfig
	autoload_err = require("@s/features/config/autoload").LoadPlayerConfig(LoadConfig)

	const Title = require("@s/build_title")
	const Library = require("@s/library")(Title)

	const Cleanup = require("@s/cleanup")
	Library.Screen.Destroying:Connect(function()
		Cleanup(Library.Screen)
	end)

	Library:Load(ConfigSchema)
	LibraryConfigActions(Library)

	if url_config and url_config ~= "" then
		const State = require("@s/state")
		const HttpService = require("@s/services").HttpService
		const Files = require("@s/features/config/files")

		const fetch_ok, raw = pcall(function()
			return game:HttpGet(url_config :: string)
		end)
		local body: string? = if fetch_ok and type(raw) == "string" then raw else nil

		if not body then
			const get_ok, get_res = pcall(HttpService.GetAsync, HttpService, url_config :: string)
			if get_ok and type(get_res) == "string" then
				body = get_res
			end
		end

		local applied = false
		local err_msg: string? = nil
		if body then
			const decode_ok, decoded = pcall(HttpService.JSONDecode, HttpService, body)
			if decode_ok and type(decoded) == "table" then
				State.ActiveConfig = "honeyday_url"
				State.SelectedConfig = "honeyday_url"
				const ok_imp, err_imp = Files.Import(decoded)
				applied = ok_imp
				err_msg = err_imp
			else
				err_msg = "Invalid JSON at config URL"
			end
		else
			err_msg = "Failed to fetch config URL"
		end

		if applied then
			print("[Atlas] Applied config from URL argument")
			if State.Notify then
				State.Notify("Config Loaded", "Applied config from URL", { Type = "info" })
			end
		else
			warn(`[Atlas] URL config failed: {tostring(err_msg)}`)
			if State.Notify then
				State.Notify("Config URL Error", tostring(err_msg or "Failed to load config URL"), { Type = "error" })
			end
		end
	end
	return true
end, function(message)
	return debug.traceback(tostring(message), 2)
end)
_G.loading = nil

if not ok then
	error(initialized, 0)
elseif not initialized then
	return
end

if autoload_err then
	const notify = assert(require("@s/state").Notify)
	notify("Autofarm not started", `{autoload_err}\nLoad a config and set it as your autoload.`, {
		Type = "error",
		Persistent = true,
	})
end

const ClaimHive = require("@s/checks/hive")
ClaimHive()

if not require("@s/state").Active then
	return
end

require("@s/listeners")
require("@s/tasks/setup")
require("@s/integrations/dashboard").Connect()
require("@s/tasks").Start()
