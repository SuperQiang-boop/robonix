"""Read the live map and test the loopback-only, motion-free preview."""
import asyncio
import os
import subprocess
import sys
import time

import map_pb2
import navigation_pb2
import rclpy
from map.msg import MapLifecycle
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseWithCovarianceStamped
from mcp import ClientSession
from mcp.client.streamable_http import streamablehttp_client
from rclpy.qos import QoSProfile, DurabilityPolicy
from verify import ATLAS, Transport, call


def connect(provider, contract, transport):
    return ATLAS.connect_capability(consumer_id='cad_teb_check', provider_id=provider,
                                    contract_id=contract, transport=transport)


def check_topics():
    rclpy.init()
    n = rclpy.create_node('cad_teb_readback')
    channels = []
    values = {}
    try:
        for key, cls in [('occupancy_grid', OccupancyGrid), ('pose', PoseWithCovarianceStamped),
                         ('lifecycle', MapLifecycle)]:
            ch = connect('mapping', 'robonix/service/map/'+key, Transport.ROS2)
            channels.append(ch)
            qos = 1 if key == 'pose' else QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            n.create_subscription(cls, ch.endpoint, lambda m, k=key: values.update({k:m}), qos)
        deadline = time.monotonic()+6
        while len(values) < 3 and time.monotonic() < deadline:
            rclpy.spin_once(n, timeout_sec=.1)
        print('topics', list(values))
        assert values['lifecycle'].map_id == '5l_lab'
        assert values['pose'].header.frame_id == 'map'
        assert len(values['occupancy_grid'].data) == 857*997
    finally:
        for ch in channels:
            ch.close()
        n.destroy_node()
        rclpy.shutdown()


async def semantic(rejection):
    with connect('semantic_navigation','robonix/skill/semantic_navigation/navigate_landmark',
                 Transport.MCP) as ch:
        async with streamablehttp_client(ch.endpoint) as (reader, writer, _):
            async with ClientSession(reader, writer) as session:
                await session.initialize()
                for tool in (await session.list_tools()).tools:
                    if tool.name.endswith('navigate_landmark'):
                        print(tool.name, tool.inputSchema)
                        result = await session.call_tool(tool.name, {'name':'去栅格测试点'})
                        print(result)
                        if not rejection:
                            assert not result.isError
                            run_id = result.structuredContent['result']['run_id']
                            await asyncio.sleep(.5)
                            for action in ('status', 'cancel'):
                                response = await session.call_tool(action, {'run_id':run_id})
                                print(action, response)
                                assert not response.isError
                                data = response.structuredContent['result']
                                assert data['known'] if action == 'status' else data['accepted']
                            await asyncio.sleep(.7)
                            final = await session.call_tool('status', {'run_id':run_id})
                            print('semantic terminal',final.structuredContent)
                            assert final.structuredContent['result']['state'] == 'CANCELED'
                        else:
                            assert result.isError and rejection in str(result)
                        return
                raise RuntimeError('semantic navigation tool missing')


if __name__ == '__main__':
    synthetic = os.environ.get('ROS_DOMAIN_ID') == '89'
    unified = os.environ.get('G1_CAD_PREVIEW') == '1' and os.environ.get('ROS_DOMAIN_ID') == '87'
    if unified:
        if os.environ.get('ROBONIX_ATLAS') != '127.0.0.1:50051':
            raise RuntimeError('local preview required')
        providers = {p.id: p.state.name for p in ATLAS.query(raise_on_error=True)}
        print(providers)
        if any(p in providers for p in ('g1_chassis', 'g1_arm', 'nav2', 'g1_basic_movement')):
            raise RuntimeError('unexpected motion provider')
        for p in ('mapping', 'cad_teb', 'scene', 'realsense_camera', 'robot_description'):
            if providers.get(p) != 'ACTIVE':
                raise RuntimeError(p+' not active')
        if providers['semantic_navigation'] == 'INACTIVE':
            # The skill generates its own private Driver stub under the same module name.
            stubs = '../packages/semantic_navigation/rbnx-build/codegen/proto_gen'
            env = dict(os.environ, PYTHONPATH=stubs+os.pathsep+os.environ['PYTHONPATH'])
            subprocess.run([sys.executable, 'verify.py', 'semantic_navigation', '1'],
                           env=env, check=True)
    elif os.environ.get('ROBONIX_ATLAS') != ('127.0.0.1:50189' if synthetic else '127.0.0.1:50187'):
        raise RuntimeError('isolated preview Atlas required')
    check_topics()
    pose = call('mapping','robonix/service/map/get_pose','GetPose',map_pb2.GetPose_Request())
    assert pose.ok
    root = 'robonix/service/navigation/navigate'
    req = navigation_pb2.Navigate_Request()
    req.goal.header.frame_id = 'map'
    req.goal.pose.position.x = -6.
    req.goal.pose.position.y = 2.3
    req.goal.pose.orientation.w = 1.
    reply = call('cad_teb',root,'Navigate',req)
    if synthetic:
        assert reply.accepted and reply.run_id
    elif not reply.accepted:
        assert reply.detail in ('start outside traversable area', 'goal outside traversable area', 'no path')
    if reply.accepted:
        time.sleep(1.)
    key = reply.run_id or 'absent'
    status = call('cad_teb',root+'/status','GetNavigationStatus',
                  navigation_pb2.GetNavigationStatus_Request(run_id=key))
    canceled = call('cad_teb',root+'/cancel','CancelNavigation',
                    navigation_pb2.CancelNavigation_Request(run_id=key))
    assert status.known == canceled.accepted == reply.accepted
    if reply.accepted:
        assert 'vx=' in status.detail
        time.sleep(.4)
        result = call('cad_teb', root+'/status', 'GetNavigationStatus',
                      navigation_pb2.GetNavigationStatus_Request(run_id=key))
        assert result.state == 'CANCELED'
    asyncio.run(semantic('' if reply.accepted else reply.detail))
