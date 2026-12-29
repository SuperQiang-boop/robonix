"""Exercise the semantic skill in the isolated, motor-free CAD deployment."""
import asyncio
import json
import os
import sys

from mcp import ClientSession
from mcp.client.streamable_http import streamablehttp_client
from verify import ATLAS, Transport, driver


async def check(name):
    if (os.getenv("ROBONIX_ATLAS"), os.getenv("ROS_DOMAIN_ID")) != ("127.0.0.1:50051", "87"):
        raise RuntimeError("use scripts/check.sh object NAME")
    states = {p.id: p.state.name for p in ATLAS.query(raise_on_error=True)}
    if any(p in states for p in ("g1_chassis", "g1_arm", "nav2", "g1_basic_movement")):
        raise RuntimeError("motion provider present")
    if not all(states.get(p) == "ACTIVE" for p in ("mapping", "scene", "cad_teb")):
        raise RuntimeError("preview services unavailable")
    if states["semantic_navigation"] == "INACTIVE":
        driver("semantic_navigation", 1)
    with ATLAS.connect_capability(
        consumer_id="cad_teb_check", provider_id="semantic_navigation",
        contract_id="robonix/skill/semantic_navigation/navigate_landmark", transport=Transport.MCP,
    ) as channel:
        async with streamablehttp_client(channel.endpoint) as (reader, writer, _):
            async with ClientSession(reader, writer) as client:
                await client.initialize()

                async def call(tool, args):
                    reply = await client.call_tool(tool, args)
                    if reply.isError:
                        if tool == "navigate_landmark":
                            print(reply.content[0].text, file=sys.stderr)
                            return None
                        raise RuntimeError(reply.content[0].text)
                    data = reply.structuredContent["result"]
                    print(tool, data, flush=True)
                    return data

                task = await call("navigate_landmark", {"name": name})
                if task is None:
                    return False
                if not task["accepted"] or not task["run_id"]:
                    raise RuntimeError("preview rejected")
                args = {"run_id": task["run_id"]}
                try:
                    await asyncio.sleep(2)
                    status = await call("status", args)
                    detail = json.loads(status["detail"])["navigation_detail"]
                    if status["state"] != "RUNNING" or not detail.startswith("preview only vx="):
                        raise RuntimeError(f"no live TEB preview: {detail}")
                finally:
                    await call("cancel", args)
                for _ in range(10):
                    await asyncio.sleep(.25)
                    final = await call("status", args)
                    if final["state"] == "CANCELED":
                        return True
                raise RuntimeError("cancellation unconfirmed")


if __name__ == "__main__":
    sys.exit(0 if asyncio.run(check(sys.argv[1])) else 1)
