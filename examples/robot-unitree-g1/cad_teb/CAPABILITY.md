# CAD + TEB

The mapping instance exposes the live map pose and mode over gRPC and advertises the occupancy grid, point cloud, pose and latched map identity over ROS 2. The navigation instance forwards Navigate, GetNavigationStatus and CancelNavigation to the RK3588 over the generated ROS 2 service types. Both instances use Driver INIT and ACTIVATE before serving requests.

The preview needs 5l_lab, fresh localization, CAD scans, and an isolated TEB input and cancel service. It never controls locomotion. RUNNING means a preview is active. Cancellation requires a TEB acknowledgement. A 1 s output timeout or input loss fails the preview. No preview claims physical arrival.

In explicit autonomous mode only the semantic skill may start real motion. Use semantic_navigation for a fresh user navigation request. Never replay or retry. Only 已到达 confirms arrival. A preview success confirms planning alone.
