-- 保留轮式里程计和前端扫描匹配，仅为回环模式开启后端约束和优化。
include "wheel_odom.lua"

POSE_GRAPH.optimize_every_n_nodes = 30
POSE_GRAPH.optimization_problem.ceres_solver_options.num_threads = 2

-- 限制 K3 上的候选约束数量和搜索范围，降低相似走廊误匹配风险。
POSE_GRAPH.constraint_builder.sampling_ratio = 0.15
POSE_GRAPH.constraint_builder.max_constraint_distance = 6.
POSE_GRAPH.constraint_builder.min_score = 0.67
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 0.5
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.angular_search_window = math.rad(20.)
POSE_GRAPH.constraint_builder.log_matches = true

POSE_GRAPH.global_sampling_ratio = 0.003
POSE_GRAPH.global_constraint_search_after_n_seconds = 10.
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.75

return options
