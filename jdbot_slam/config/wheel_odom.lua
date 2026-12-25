-- 复用纯激光建图参数。底盘只发里程计消息，map → odom → base_footprint
-- 仍由 Cartographer 发布，避免与底盘重复发布 TF。
include "no_odom.lua"
options.use_odometry = true

return options
