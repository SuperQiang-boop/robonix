"""Submit one named goal from the operator panel and print its status."""
import asyncio
import sys

from mcp import ClientSession
from mcp.client.streamable_http import streamablehttp_client
from verify import ATLAS, Transport


async def navigate(name):
    with ATLAS.connect_capability(consumer_id='cad_teb_check', provider_id='semantic_navigation',
            contract_id='robonix/skill/semantic_navigation/navigate_landmark',
            transport=Transport.MCP) as channel:
        async with streamablehttp_client(channel.endpoint) as (reader, writer, _):
            async with ClientSession(reader, writer) as client:
                await client.initialize()

                async def call(tool, args):
                    reply = await asyncio.wait_for(client.call_tool(tool, args), 45)
                    if reply.isError:
                        raise RuntimeError(reply.content[0].text)
                    return reply.structuredContent['result']

                result = await call('navigate_landmark', {'name': name})
                print(result, flush=True)
                if not result['accepted'] or not result['run_id']:
                    raise RuntimeError('目标未被接受')
                while True:
                    await asyncio.sleep(.5)
                    status = await call('status', {'run_id': result['run_id']})
                    print(status, flush=True)
                    if status['state'] != 'RUNNING':
                        return status['state'] == 'SUCCEEDED'


if __name__ == '__main__':
    sys.exit(0 if asyncio.run(navigate(sys.argv[1])) else 1)
