"""Read the active map with Scene's actual map-binding helpers."""
from scene_service.map_binding import choose_map_binding, read_latched_lifecycle
from robonix_api import ATLAS
from robonix_api.atlas_types import Transport
from robonix_api.ros import RosBackend

try:
    with ATLAS.connect_channel(consumer_id='cad_teb_scene_check', provider_id='mapping',
                                  contract_id='robonix/service/map/lifecycle', transport=Transport.ROS2) as channel:
        binding = choose_map_binding(read_latched_lifecycle(channel, 6), None, None)
        print(binding)
        assert (binding.source, binding.map_id, binding.mode, binding.generation) == (
            'lifecycle', '5l_lab', 'localization', 0)
finally:
    backend = RosBackend.get()
    backend.shutdown()
    # ROS shutdown signals the daemon executor but does not join it.
    if backend._spin_thread:
        backend._spin_thread.join(timeout=2)
        assert not backend._spin_thread.is_alive()
