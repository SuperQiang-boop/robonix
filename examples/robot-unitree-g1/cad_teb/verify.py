"""Exercise the isolated service deployment using Atlas and generated clients."""
import json
import sys
import time

import grpc
import lifecycle_pb2
import map_pb2
import navigation_pb2
import robonix_contracts_pb2_grpc as stubs
from robonix_api import ATLAS
from robonix_api.atlas_types import Transport


def call(provider, contract, method, request):
    caps = ATLAS.find_capability(contract_id=contract, provider_id=provider, transport=Transport.GRPC)
    if len(caps) != 1:
        raise RuntimeError(f"{provider} {contract}: {len(caps)} candidates")
    conn = ATLAS.connect_capability(consumer_id='cad_teb_check', provider_id=provider,
                                    contract_id=contract, transport=Transport.GRPC)
    try:
        with grpc.insecure_channel(conn.endpoint) as channel:
            name = ''.join(s.title().replace('_','') for s in contract.split('/'))
            stub = getattr(stubs, name+'Stub')(channel)
            result = getattr(stub, method)(request, timeout=18)
            print(provider, method, result, flush=True)
            return result
    finally:
        conn.close()


def driver(provider, cmd):
    ns = {'mapping':'lifecycle','cad_teb':'lifecycle',
          'semantic_navigation':'skill/semantic_navigation'}[provider]
    cfg = {'map_id':'5l_lab'} if provider != 'semantic_navigation' else {
        'landmarks_file':'cad_teb/landmarks.yaml', 'expected_map_id':'5l_lab',
        'require_verified':False,'navigation_provider_id':'cad_teb','mapping_provider_id':'mapping'}
    result = call(provider, 'robonix/'+ns+'/driver', 'Driver',
                  lifecycle_pb2.Driver_Request(command=cmd, config_json=json.dumps(cfg)))
    if not result.ok:
        raise RuntimeError(result.error)


if __name__ == '__main__':
    if sys.argv[1] == 'pose':
        pose = call('mapping','robonix/service/map/get_pose','GetPose',map_pb2.GetPose_Request())
        if not pose.ok:
            raise RuntimeError(pose.detail)
    else:
        for cmd in sys.argv[2:]:
            driver(sys.argv[1], int(cmd))
