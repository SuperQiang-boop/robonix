---
description: Short operator-requested velocity commands for the G1.
---

# G1 basic movement

Use robonix/skill/g1_basic_movement/move only on an explicit request for direct movement. Never substitute it for landmark navigation or retry a rejected request. Specify vx, vy in m/s, wz in rad/s and duration_s between 0.1 and 1 second. Planar speed must be at most 0.25 m/s, lateral speed at most 0.15 m/s and yaw rate at most 0.30 rad/s. A stale fusion scan or range at or below 0.5 m inhibits motion. No route planning or arrival verification. Use robonix/skill/g1_basic_movement/stop to interrupt.
