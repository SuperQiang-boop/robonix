"""Forward only the loopback ports advertised by this split deployment."""
import os
import subprocess
import sys
from urllib.parse import urlsplit

from robonix_api import ATLAS
from robonix_api.atlas_types import Transport


def forward(direction, names):
    providers = {p.id: p for p in ATLAS.query(raise_on_error=True)}
    ports = set()
    for name in names:
        provider = providers[name]
        print(name, provider.state.name, flush=True)
        if provider.state.name != 'ACTIVE':
            raise RuntimeError(f'{name} not active')
        for cap in provider.capabilities:
            if cap.transport not in (Transport.GRPC, Transport.MCP):
                continue
            if name in ('liaison', 'executor') and cap.transport != Transport.GRPC:
                continue
            if name == 'soma' and cap.contract_id != 'robonix/system/soma/footprint':
                continue
            with ATLAS.connect_capability(consumer_id='cad_teb_check', provider_id=name,
                    contract_id=cap.contract_id, transport=cap.transport) as channel:
                endpoint = channel.endpoint
                address = urlsplit(endpoint if '://' in endpoint else '//' + endpoint)
                if address.hostname not in ('localhost', '127.0.0.1') or not address.port:
                    raise RuntimeError(f'unexpected endpoint for {name}')
                ports.add(address.port)
    for port in sorted(ports):
        subprocess.run(['ssh', '-F', os.environ['G1_WIFI_SSH'], '-S', os.environ['NX_CONTROL'],
                        '-O', 'forward', direction, f'127.0.0.1:{port}:127.0.0.1:{port}',
                        os.environ['NX_HOST']], check=True)


if __name__ == '__main__':
    if sys.argv[1] == 'scene':
        forward('-R', ['scene'])
    else:
        forward('-L', ['soma', 'mapping', 'cad_teb', 'realsense_camera', 'semantic_navigation',
                       'liaison', 'executor'])
