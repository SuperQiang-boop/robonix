"""Submit one named goal from the operator panel and print its status."""
import asyncio
import json
import sys


def goal_rejected(message):
    return 'navigation rejected landmark' in message and message.endswith((
        ': no path', ': goal outside traversable area', ': invalid map goal',
        ': invalid region for goal', ': invalid region polygon',
    ))


def task_exit_code(status):
    if not status.get('known'):
        return 1
    detail = json.loads(status['detail'])
    if detail.get('remote_terminal') is not True or detail.get('single_flight_busy') is not False:
        return 1
    if status['state'] == 'SUCCEEDED':
        return 0
    return 3 if status['state'] in ('FAILED', 'CANCELED') else 1


async def navigate(name):
    from mcp import ClientSession
    from mcp.client.streamable_http import streamablehttp_client
    from verify import ATLAS, Transport

    with ATLAS.connect_capability(consumer_id='cad_teb_check', provider_id='semantic_navigation',
            contract_id='robonix/skill/semantic_navigation/navigate_landmark',
            transport=Transport.MCP) as channel:
        async with streamablehttp_client(channel.endpoint) as (reader, writer, _):
            async with ClientSession(reader, writer) as client:
                await client.initialize()

                async def call(tool, args):
                    reply = await asyncio.wait_for(client.call_tool(tool, args), 45)
                    if reply.isError:
                        message = reply.content[0].text
                        if tool == 'navigate_landmark' and goal_rejected(message):
                            print(message, flush=True)
                            return {'accepted': False}
                        raise RuntimeError(message)
                    return reply.structuredContent['result']

                result = await call('navigate_landmark', {'name': name})
                print(result, flush=True)
                if result['accepted'] is False:
                    return 3
                if not result['accepted'] or not result['run_id']:
                    raise RuntimeError('目标未被接受')
                while True:
                    await asyncio.sleep(.5)
                    status = await call('status', {'run_id': result['run_id']})
                    print(status, flush=True)
                    if status['state'] != 'RUNNING':
                        return task_exit_code(status)


if __name__ == '__main__':
    sys.exit(asyncio.run(navigate(sys.argv[1])))
