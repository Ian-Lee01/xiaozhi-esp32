#pragma once

// M3-B: register the device-side `self.robot.*` MCP tools and the local `mcp` console
// diagnostic command (`mcp list` / `mcp call <tool> [json]`) that feeds JSON-RPC into the
// same McpServer dispatcher the cloud uses.
void RegisterXiaokouRobotTools();
