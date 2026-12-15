#!/usr/bin/env python3
"""Call one tool of the running CAP MCP server and print its result.

    pixi run mcp-call                                  # list tools and arguments
    pixi run mcp-call cap_get_robot_state
    pixi run mcp-call cap_set_gripper '{"arm": "left", "position": 1.0}'

Images in a result are reported by size, not printed.
"""

from __future__ import annotations

import argparse
import asyncio
import json

from mcp import ClientSession
from mcp.client.streamable_http import streamablehttp_client


async def run(url: str, tool: str | None, arguments: dict) -> int:
    async with (
        streamablehttp_client(url) as (reader, writer, _),
        ClientSession(reader, writer) as session,
    ):
        await session.initialize()
        if tool is None:
            for item in (await session.list_tools()).tools:
                print(f"{item.name}  {json.dumps(item.inputSchema.get('properties', {}))}")
            return 0
        result = await session.call_tool(tool, arguments)
        for content in result.content:
            if content.type == "text":
                print(content.text)
            else:
                print(f"[{content.type}: {len(getattr(content, 'data', '') or '')} base64 chars]")
        print(f"MCP-CALL {'FAIL' if result.isError else 'PASS'}")
        return 1 if result.isError else 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("tool", nargs="?")
    parser.add_argument("arguments", nargs="?", default="{}", help="JSON object")
    parser.add_argument("--url", default="http://127.0.0.1:8222/mcp/")
    args = parser.parse_args()
    return asyncio.run(run(args.url, args.tool, json.loads(args.arguments)))


if __name__ == "__main__":
    raise SystemExit(main())
