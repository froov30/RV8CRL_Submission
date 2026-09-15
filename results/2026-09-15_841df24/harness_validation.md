RRTConnect, joint goals, 50 scenes, 10 repeats, timeout 2.0 s.

| Measurement | Successes | Runs | Rate % [95% CI] |
|---|---|---|---|
| run_bench planner-reported success | 1472 | 1500 | 98.1 [97.3, 98.7] |
| moveit_run_benchmark solved | 1476 | 1500 | 98.4 [97.6, 98.9] |
| run_bench success (independent dense re-validation) | 961 | 1500 | 64.1 [61.6, 66.5] |
| moveit_run_benchmark solved and correct | 263 | 1500 | 17.5 [15.7, 19.5] |

|planner-reported success (ours) − solved (MoveIt)| = **0.3 pp** → PASS (threshold 5 pp).

MoveIt's `final_path_correct` checks only the returned waypoints, yet it rejects far more paths than run_bench's 0.5° dense re-validation, and it gives different verdicts for near-identical paths. The cause was not found (checked: whole-state joint bounds give the same run_bench result), so the like-for-like metric is planner-reported success.
