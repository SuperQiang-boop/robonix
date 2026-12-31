#!/bin/bash
set -eo pipefail
cd cad_teb; export ROBONIX_ATLAS=127.0.0.1:50051 ROS_DOMAIN_ID=87 PATH=/usr/bin:$HOME/.cargo/bin:$HOME/.local/bin:$PATH; source scripts/env.sh; export NO_PROXY='*' no_proxy='*'
for p in "$@"; do
PYTHONPATH="$PWD/../packages/$p/rbnx-build/codegen/proto_gen:$PYTHONPATH" /usr/bin/python3 - "$p" <<'PY'
import sys,asyncio,lifecycle_pb2
from verify import call,ATLAS,Transport
from mcp import ClientSession
from mcp.client.streamable_http import streamablehttp_client
p=sys.argv[1]
ns='robonix/skill/'+p+'/'
states={v.id:v.state.name for v in ATLAS.query(raise_on_error=True)}
print(p,states[p])
if states[p]=='INACTIVE':
 r=call(p,ns+'driver','Driver',lifecycle_pb2.Driver_Request(command=1,config_json='{}'))
 assert r.ok
assert ATLAS.query(id=p,raise_on_error=True)[0].state.name == 'ACTIVE'
async def check():
 with ATLAS.connect_capability(consumer_id='cad_teb_check',provider_id=p,contract_id=ns+({'g1_arm_actions':'run','semantic_navigation':'navigate_landmark','g1_basic_movement':'move'}[p]),transport=Transport.MCP) as ch:
  async with streamablehttp_client(ch.endpoint) as (rd,wr,_):
   async with ClientSession(rd,wr) as client:
    await client.initialize()
    print([(t.name,t.inputSchema.get('required')) for t in (await client.list_tools()).tools])
asyncio.run(check())
PY
done
/usr/bin/python3 -c "from verify import ATLAS;print({p.id:p.state.name for p in ATLAS.query() if p.id in ['semantic_navigation','g1_arm_actions','cad_teb','g1_chassis','g1_arm','g1_basic_movement']})"
