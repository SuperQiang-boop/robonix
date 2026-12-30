import asyncio
import math
import time
from unittest.mock import AsyncMock
from types import SimpleNamespace

import pytest

from scene_service import mcp_tools


class _Store:
    map_id = "3f_demo"

    def list(self):
        return [
            SimpleNamespace(
                annotation_id="anno.315",
                kind="region",
                name="room 315",
                points=[(0.0, 0.0), (2.0, 0.0), (2.0, 3.0), (0.0, 3.0)],
                theta=0.5,
                stale=False,
                stale_reason="",
                updated_at=123.0,
            ),
            SimpleNamespace(
                annotation_id="anno.poi",
                kind="poi",
                name="charging spot",
                points=[(1.0, 1.0)],
                theta=None,
                stale=False,
                stale_reason="",
                updated_at=124.0,
            ),
        ]


def test_list_regions_returns_regions_with_goal_region_ids_and_full_geometry():
    mcp_tools.attach_annotation_store(_Store())
    response = asyncio.run(mcp_tools.list_regions(mcp_tools.ListRegions_Request()))

    assert response.map_id == "3f_demo"
    assert len(response.regions) == 1
    region = response.regions[0]
    assert region.id == "scene.region.anno.315"
    assert region.kind == "region"
    assert region.name == "room 315"
    assert region.points_xy == [0.0, 0.0, 2.0, 0.0, 2.0, 3.0, 0.0, 3.0]
    assert region.stale is False


def test_list_regions_reports_annotation_store_unavailable():
    mcp_tools.attach_annotation_store(None)
    with pytest.raises(RuntimeError, match="annotation store is unavailable"):
        asyncio.run(mcp_tools.list_regions(mcp_tools.ListRegions_Request()))


class _Registry:
    async def snapshot(self):
        return {}


def test_list_objects_keeps_region_entries_for_v1_compatibility():
    mcp_tools.attach_state(registry=_Registry())
    mcp_tools.attach_annotation_store(_Store())
    response = asyncio.run(mcp_tools.list_objects(mcp_tools.ListObjects_Request()))
    assert [obj.id for obj in response.objects] == ["scene.region.anno.315"]


class _StaleStore(_Store):
    def list(self):
        regions = super().list()
        regions[0].stale = True
        regions[0].stale_reason = "map epoch changed"
        return regions


def test_goal_region_rejects_stale_geometry_before_navigation():
    mcp_tools.attach_annotation_store(_StaleStore())
    response = asyncio.run(
        mcp_tools.goal_region(mcp_tools.GoalRegion_Request(region_id="scene.region.anno.315"))
    )
    assert response.reachable is False
    assert "is stale" in response.reason
    assert "map epoch changed" in response.reason

@pytest.mark.parametrize("theta,x,age,expected", [
    (None, 3., 0., math.pi),
    (None, 1., 0., -2.5),
    (0., 3., 0., 0.),
    (None, 3., 3., None),
])
def test_center_only_region_heading(monkeypatch, theta, x, age, expected):
    region = _Store().list()[0]
    region.theta = theta
    pose = SimpleNamespace(x=x, y=1.5, yaw=-2.5, frame_id="map")
    robot = SimpleNamespace(pose=pose, attributes={"is_robot": True}, missing=False,
                            last_seen=time.time()-age)
    grid = SimpleNamespace(header=SimpleNamespace(frame_id="map"),
                           info=SimpleNamespace(width=10, height=10))
    monkeypatch.setenv("SCENE_REGION_CENTER_ONLY", "1")
    monkeypatch.setattr(mcp_tools, "_ANNO_STORE", SimpleNamespace(list=lambda: [region]))
    monkeypatch.setattr(mcp_tools, "_ROBOT_GEOMETRY", SimpleNamespace(current=lambda: object()))
    monkeypatch.setattr(mcp_tools, "_HUB", SimpleNamespace(
        has=lambda key: True, latest=lambda key: (grid, 0, 1)))
    monkeypatch.setattr(mcp_tools, "_registry", lambda: SimpleNamespace(
        snapshot=AsyncMock(return_value={"robot": robot})))
    monkeypatch.setattr(mcp_tools, "room_goal",
                        lambda *args, yaw_candidates, **kw: (1., 1.5, yaw_candidates[0]))
    result = asyncio.run(mcp_tools.goal_region(
        mcp_tools.GoalRegion_Request(region_id="scene.region.anno.315")))
    assert result.reachable == (expected is not None)
    if expected is not None:
        assert result.yaw == pytest.approx(expected)
