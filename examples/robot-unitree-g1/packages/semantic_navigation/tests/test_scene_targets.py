import asyncio
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from semantic_navigation.core import LandmarkError, LandmarkStore
from semantic_navigation.scene_targets import resolve_target, select_object


def snapshot():
    return dict(map_id="5l_lab", generation=0, generation_supported=True, objects=[
        dict(id="scene.object.0007", label="shelf_unit", frame_id="map",
             x=1., y=2., last_seen_unix=time.time()),
    ])


class Targets(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.store = LandmarkStore.from_path(Path(__file__).resolve().parents[3]/"cad_teb/landmarks.yaml")
        mock = patch("semantic_navigation.scene_targets._scene_call")
        self.call = mock.start()
        self.addCleanup(mock.stop)

    async def resolve(self, name, verified=False):
        return await resolve_target(self.store, name, "5l_lab", 0, verified, "scene", 1.)

    async def test_static_first(self):
        self.assertEqual((await self.resolve("去栅格测试点")).id, "grid_preview")
        with self.assertRaises(LandmarkError):
            await self.resolve("测试点", True)
        with self.assertRaises(LandmarkError):
            await self.resolve("shelf_unit", True)
        self.call.assert_not_called()

    async def test_disabled_or_timed_out(self):
        with self.assertRaises(LandmarkError):
            await resolve_target(self.store, "货架", "5l_lab", 0, False, "", 1.)
        self.call.assert_not_called()
        self.call.side_effect = asyncio.TimeoutError()
        with self.assertRaisesRegex(LandmarkError, "timed out"):
            await self.resolve("货架")

    async def test_approach_not_centroid(self):
        for name in ("shelf_unit_0007", "scene.object.0007", "shelf_unit", "去货架旁边"):
            self.call.side_effect = [snapshot(), dict(reachable=True, x=-6., y=2.3, yaw=.1), snapshot()]
            result = await self.resolve(name)
            self.assertEqual((result.id, result.x, result.y, result.yaw),
                             ("scene.object.0007", -6., 2.3, .1))
            self.assertEqual(self.call.await_args_list[-2].args[2]["object_id"], result.id)

    async def test_target_changes(self):
        changed = snapshot()
        changed["objects"][0]["x"] += .2
        for after in (changed, dict(snapshot(), generation=1), dict(snapshot(), objects=[])):
            self.call.side_effect = [snapshot(), dict(reachable=True, x=0., y=1., yaw=.1), after]
            with self.assertRaises(LandmarkError):
                await self.resolve("货架")

    async def test_invalid_goals(self):
        for goal in (dict(reachable=False), dict(reachable=True, x=float("nan"), y=2., yaw=0.)):
            self.call.side_effect = [snapshot(), goal]
            with self.assertRaises(LandmarkError):
                await self.resolve("货架")

    def test_ambiguous(self):
        scene = snapshot()
        scene["objects"].append(dict(scene["objects"][0], id="scene.object.0008"))
        with self.assertRaisesRegex(LandmarkError, "shelf_unit_0008"):
            select_object("货架", scene, "5l_lab", 0)
        obj, _ = select_object("shelf_unit_0007", scene, "5l_lab", 0)
        self.assertEqual(obj["id"], "scene.object.0007")

    def test_invalid_objects(self):
        for update in (dict(frame_id="odom"), dict(last_seen_unix=0), dict(missing=True),
                       dict(id="scene.region.0007"), dict(label="robot")):
            scene = snapshot()
            scene["objects"][0].update(update)
            with self.assertRaises(LandmarkError):
                select_object("scene.object.0007", scene, "5l_lab", 0)

    async def test_region(self):
        rid = "scene.region.anno.d3d9be87"
        obj = dict(id=rid, label="区域一", x=0., y=0.)
        scene = dict(snapshot(), objects=[obj])
        region = dict(id=rid, name="区域一", kind="region", stale=False,
                      points_xy=[-.1, -.1, .1, -.1, .1, .1, -.1, .1])
        listing = dict(map_id=".live", regions=[region])
        goal = dict(reachable=True, x=0., y=0., yaw=0.)
        for query in ("导航到「区域一」", rid):
            self.call.side_effect = [scene, listing, goal, listing, scene]
            result = await self.resolve(query)
            self.assertEqual(result.id, rid)
            self.assertEqual(len(result.region), 4)
            self.assertEqual(self.call.await_args_list[-3].args[1:], ("goal_region", {"region_id": rid}))
        for responses in (
            [scene, dict(listing, map_id="other")],
            [scene, dict(listing, regions=[dict(region, stale=True)])],
            [scene, listing, goal, dict(listing, regions=[dict(region, updated_at_unix=1)])],
            [scene, listing, goal, listing, dict(scene, generation=1)],
            [scene, listing, dict(goal, reachable=False), listing],
            [scene, listing, dict(goal, x=.2), listing],
            [dict(scene, objects=[obj, dict(obj, id="scene.region.anno.other")])],
            [dict(scene, objects=[obj, dict(snapshot()["objects"][0], label="区域一")])],
        ):
            self.call.side_effect = responses
            with self.assertRaises(LandmarkError):
                await self.resolve("区域一")

    def test_only_scene_region_carries_polygon(self):
        import json
        from unittest.mock import Mock
        from semantic_navigation import service
        polygon = [[0., 0.], [1., 0.], [1., 1.]]
        for key in ('scene.region.anno.a', 'scene.object.0001', 'static'):
            target = Mock(id=key, region=polygon, frame_id='map', x=.5, y=.3, yaw=.2)
            stub = Mock()
            with patch.object(service, '_semantic_token', 'test'), patch.object(
                service, '_navigation_stub', return_value=(Mock(), Mock(), stub)
            ):
                service._call_navigate(target)
            data = dict(stub.Navigate.call_args.kwargs['metadata'])
            if key.startswith('scene.region.'):
                self.assertEqual(json.loads(data['g1-region']), polygon)
            else:
                self.assertNotIn('g1-region', data)

    def test_region_arrival(self):
        from unittest.mock import Mock
        from semantic_navigation import service

        run = Mock(nav_run_id="test", region=((0., 0.), (1., 0.), (1., 1.), (0., 1.)))
        for token, x, expected in (("", 1.1, "SUCCEEDED"), ("live", .5, "SUCCEEDED"),
                                   ("live", 1.1, "FAILED"), ("live", None, "FAILED")):
            stub = Mock()
            stub.GetNavigationStatus.return_value = Mock(known=True, state="SUCCEEDED")
            if x is None:
                stub.GetPose.side_effect = TimeoutError()
            else:
                stub.GetPose.return_value = Mock(ok=True, frame_id="map", x=x, y=.5)
            with patch.object(service, "_semantic_token", token), patch.object(
                service, "_navigation_stub", return_value=(Mock(), Mock(), stub)
            ):
                self.assertEqual(service._call_status(run).state, expected)
                self.assertEqual(stub.GetPose.call_count, int(bool(token)))
