# Collision-geometry cost (M12)

Arm links only; the gripper geometry is the same in all three. Validity check = joint bounds + self collision (SRDF ACM) + world, in the 50 benchmark scenes. The self-collision matrix was sampled with the generated geometry and is used unchanged for all three.

| Geometry | Arm collision triangles | Check mean (µs) | Check p50 (µs) | Check p95 (µs) | Valid states % | RRTConnect success % | Planning time p50 (s, failures = timeout) | Plans | Returned path invalid |
|---|---|---|---|---|---|---|---|---|---|
| generated | 29,004 | 27.0 | 26.5 | 36.2 | 82.4 | 72.0 | 0.029 | 150 | 38 |
| hull | 21,566 | 15.1 | 13.2 | 23.4 | 82.3 | 68.0 | 0.022 | 150 | 45 |
| visual | 440,074 | 17.4 | 13.8 | 25.4 | 82.6 | 71.3 | 0.022 | 150 | 40 |
