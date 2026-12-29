"""Resolve visible Scene objects to approach poses for CAD planning previews."""
import asyncio
from functools import partial
import math
import re
import time

from .core import Landmark, LandmarkError, UnknownLandmark, normalize_text

# Scene display names append the numeric suffix of the registry id.
_LABELS = {"货架": "shelf_unit", "置物架": "shelf_unit", "打印机": "printer",
           "椅子": "chair", "桌子": "table", "键盘": "keyboard", "音箱": "speaker", "电脑": "computer"}


def select_object(query, snapshot, map_id, generation):
    if (snapshot.get("map_id") != map_id or snapshot.get("generation_supported") is not True
            or snapshot.get("generation") != generation):
        raise LandmarkError("Scene map or generation does not match localization")
    text = re.sub(r"^(?:请)?(?:导航到|带我去|走到|前往|去)", "", query.strip()).strip()
    text = re.sub(r"(?:的)?(?:旁边|附近)$", "", text).strip()
    key = normalize_text(_LABELS.get(text, text))
    matches = []
    for obj in snapshot["objects"]:
        oid, label = obj["id"], obj["label"]
        if (not re.fullmatch(r"scene\.object\.\d+", oid) or label.casefold() == "robot"
                or obj.get("missing") or obj.get("frame_id") != "map"):
            continue
        display = f"{label}_{oid.rsplit('.', 1)[1]}"
        if key and key in (normalize_text(oid), normalize_text(label), normalize_text(display)):
            matches.append((obj, display))
    if not matches:
        raise LandmarkError(f"no visible Scene object matching {query!r}")
    if len(matches) > 1:
        raise LandmarkError("choose one Scene object: " + ", ".join(d for _, d in matches))
    obj, display = matches[0]
    if not 0 <= time.time() - obj["last_seen_unix"] <= 30:
        raise LandmarkError(f"stale Scene object {display}")
    return obj, display


async def _scene_call(provider, tool, args):
    import httpx
    from mcp import ClientSession
    from mcp.client.streamable_http import streamablehttp_client
    from robonix_api import ATLAS
    from robonix_api.atlas_types import Transport

    with ATLAS.connect_capability(
        consumer_id="semantic_navigation", provider_id=provider,
        contract_id="robonix/system/scene/" + tool, transport=Transport.MCP,
    ) as channel:
        # Atlas routes this call on the robot LAN, independent of desktop proxies.
        client = partial(httpx.AsyncClient, trust_env=False, follow_redirects=True)
        async with streamablehttp_client(channel.endpoint, httpx_client_factory=client) as (reader, writer, _):
            async with ClientSession(reader, writer) as session:
                await session.initialize()
                reply = await session.call_tool(tool, args)
    if reply.isError or not reply.structuredContent:
        raise LandmarkError(f"Scene {tool} failed: {reply.content}")
    return reply.structuredContent["result"]


async def _approach(provider, query, map_id, generation):
    async def current():
        snapshot = await _scene_call(provider, "list_objects", {})
        return select_object(query, snapshot, map_id, generation)

    obj, display = await current()
    goal = await _scene_call(provider, "goal_near", {
        "object_id": obj["id"], "has_approach_yaw": False, "approach_yaw": 0.0,
    })
    if goal.get("reachable") is not True:
        raise LandmarkError(f"{display}: {goal.get('reason', 'no approach pose')}")
    if not all(type(goal[k]) in (int, float) and math.isfinite(goal[k]) for k in ("x", "y", "yaw")):
        raise LandmarkError("invalid Scene approach pose")
    # goal_near has no map epoch and can still see a recently missing track.
    latest, _ = await current()
    if (latest["id"] != obj["id"] or latest["label"] != obj["label"]
            or not math.hypot(latest["x"]-obj["x"], latest["y"]-obj["y"]) <= .10):
        raise LandmarkError("Scene target changed while computing the approach pose")
    return Landmark(id=obj["id"], name=display, aliases=(), kind="navigation",
                    map_id=map_id, map_generation=generation, frame_id="map",
                    x=goal["x"], y=goal["y"], yaw=goal["yaw"], arrival_radius=None,
                    region=None, verified=False, metadata={"source": "scene"})


async def resolve_target(store, query, map_id, generation, require_verified, provider, timeout):
    try:
        return store.resolve(query, expected_map_id=map_id, expected_generation=generation,
                             require_verified=require_verified)
    except UnknownLandmark:
        if not provider or require_verified:
            raise
    try:
        return await asyncio.wait_for(_approach(provider, query, map_id, generation), timeout)
    except LandmarkError:
        raise
    except asyncio.TimeoutError as exc:
        raise LandmarkError("Scene approach request timed out") from exc
    except Exception as exc:
        raise LandmarkError(f"Scene lookup failed: {exc}") from exc
