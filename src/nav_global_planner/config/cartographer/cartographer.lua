-- ==========================================
-- Cartographer SLAM 配置文件
-- 用于激光雷达建图的2D SLAM配置
-- 修复坐标变换同步问题的优化版本
-- ==========================================

-- 引入基础配置文件
include "map_builder.lua"         -- 地图构建器配置
include "trajectory_builder.lua"  -- 轨迹构建器配置

-- ==========================================
-- 主要配置选项
-- ==========================================
options = {
  -- 使用预定义的构建器配置
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,

  -- ==========================================
  -- 坐标系配置 - 修复TF冲突问题
  -- ==========================================
  map_frame = "map",                    -- 全局地图坐标系
  tracking_frame = "imu_link",    -- 跟踪坐标系
  published_frame = "odom",   -- 【修改】发布base_footprint坐标系变换
  odom_frame = "odom",                  -- 里程计坐标系
  provide_odom_frame = false,           -- 【修改】不提供里程计坐标系变换
  publish_frame_projected_to_2d = true, -- 是否将坐标投影到2D平面



  -- ==========================================
  -- 传感器使用配置
  -- ==========================================
  use_odometry = false,                 -- 不使用里程计数据
  use_nav_sat = false,                  -- 不使用GPS导航卫星数据
  use_landmarks = false,                -- 不使用地标数据

  -- ==========================================
  -- 传感器数量配置
  -- ==========================================
  num_laser_scans = 1,                  -- 使用1个激光雷达扫描
  num_multi_echo_laser_scans = 0,       -- 不使用多回声激光雷达
  num_subdivisions_per_laser_scan = 1,  -- 每次激光扫描的细分数
  num_point_clouds = 0,                 -- 不使用点云数据

  -- ==========================================
  -- 时间和频率配置 - 优化同步性能
  -- ==========================================
  lookup_transform_timeout_sec = 1.0,   -- 【增加】坐标变换查找超时时间(秒)
  submap_publish_period_sec = 0.2,      -- 【优化】子地图发布周期(秒)
  pose_publish_period_sec = 0.1,       -- 【提高】位姿发布周期(秒) = 50Hz
  trajectory_publish_period_sec = 0.05, -- 【优化】轨迹发布周期(秒) = 20Hz

  -- ==========================================
  -- 数据采样比率配置
  -- ==========================================
  rangefinder_sampling_ratio = 1.,      -- 激光测距仪采样比率 (1.0 = 100%)
  odometry_sampling_ratio = 1.,         -- 里程计采样比率
  fixed_frame_pose_sampling_ratio = 1., -- 固定坐标系位姿采样比率
  imu_sampling_ratio = 1.,              -- IMU采样比率
  landmarks_sampling_ratio = 1.,        -- 地标采样比率
}

-- ==========================================
-- 地图构建器配置
-- ==========================================
MAP_BUILDER.use_trajectory_builder_2d = true   -- 使用2D轨迹构建器
MAP_BUILDER.use_trajectory_builder_3d = false  -- 不使用3D轨迹构建器

-- ==========================================
-- 2D轨迹构建器配置 - 性能优化
-- ==========================================

-- 子地图配置 - 减少计算负载
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 90  -- 【增加】构建子地图所需的激光扫描数据量
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.05  -- 【添加】网格分辨率

-- 激光雷达范围配置
TRAJECTORY_BUILDER_2D.min_range = 0.15             -- 【调整】激光雷达最小有效距离(米)
TRAJECTORY_BUILDER_2D.max_range = 10.0             -- 【增加】激光雷达最大有效距离(米)
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 2.0 -- 【增加】缺失数据时的射线长度(米)

-- IMU和扫描匹配配置
TRAJECTORY_BUILDER_2D.use_imu_data = true                                      -- IMU数据开关
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true              -- 使用在线关联扫描匹配


-- 【重要】IMU重力常数 - 根据你的IMU数据调整
TRAJECTORY_BUILDER_2D.imu_gravity_time_constant = 10.  -- IMU重力时间常数(秒)


-- 实时关联扫描匹配器参数 - 提高匹配精度和速度
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.12      -- 【增加】线性搜索窗口大小(米)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(25.) -- 【添加】角度搜索窗口
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 10.   -- 平移增量代价权重
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 1e-1     -- 旋转增量代价权重

-- Ceres扫描匹配器配置 - 提高优化性能 有imu
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 1.           -- 【添加】占用空间权重
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 10              -- 【添加】平移权重
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 40                 -- 【添加】旋转权重
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.use_nonmonotonic_steps = false  -- 【添加】
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 20         -- 【添加】最大迭代次数
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.num_threads = 1                 -- 【添加】线程数

-- 运动滤波器配置 - 减少不必要的更新
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 0.3                   -- 【添加】最大时间间隔
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.1                -- 【添加】最大距离间隔
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(1.)         -- 【添加】最大角度间隔

-- ==========================================
-- 位姿图优化配置 - 减少计算延迟
-- ==========================================

-- 优化问题配置
POSE_GRAPH.optimization_problem.huber_scale = 1e2                    -- Huber损失函数尺度参数
POSE_GRAPH.optimization_problem.acceleration_weight = 1e3            -- 【添加】加速度权重
POSE_GRAPH.optimization_problem.rotation_weight = 3e5               -- 【添加】旋转权重
POSE_GRAPH.optimize_every_n_nodes = 150                             -- 【增加】每N个节点执行一次优化


-- 局部SLAM位姿权重 - 平衡IMU和激光数据
POSE_GRAPH.optimization_problem.local_slam_pose_translation_weight = 1e5  -- 局部SLAM平移权重
POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 1e5     -- 局部SLAM旋转权重

POSE_GRAPH.optimize_every_n_nodes = 90    -- 优化频率


-- 约束构建器配置 - 提高回环检测性能
POSE_GRAPH.constraint_builder.min_score = 0.75                      -- 约束的最小匹配分数阈值
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.7   -- 【添加】全局定位最小分数
POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 1.1e4  -- 【添加】回环闭合平移权重
POSE_GRAPH.constraint_builder.loop_closure_rotation_weight = 1e5     -- 【添加】回环闭合旋转权重

-- 减少采样比率，避免过多约束
POSE_GRAPH.constraint_builder.sampling_ratio = 0.4             -- 降低采样比率
POSE_GRAPH.constraint_builder.max_constraint_distance = 15.    -- 限制约束距离

-- Fast correlative scan matcher配置
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 7.    -- 【添加】
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.angular_search_window = math.rad(30.)  -- 【添加】
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.branch_and_bound_depth = 7   -- 【添加】

-- Ceres scan matcher配置
POSE_GRAPH.constraint_builder.ceres_scan_matcher.occupied_space_weight = 20.             -- 【添加】
POSE_GRAPH.constraint_builder.ceres_scan_matcher.translation_weight = 10.               -- 【添加】
POSE_GRAPH.constraint_builder.ceres_scan_matcher.rotation_weight = 1.                   -- 【添加】
POSE_GRAPH.constraint_builder.ceres_scan_matcher.ceres_solver_options.use_nonmonotonic_steps = true  -- 【添加】
POSE_GRAPH.constraint_builder.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 10        -- 【添加】
POSE_GRAPH.constraint_builder.ceres_scan_matcher.ceres_solver_options.num_threads = 1               -- 【添加】

-- 优化器配置 - 减少计算时间
POSE_GRAPH.optimization_problem.ceres_solver_options.use_nonmonotonic_steps = false     -- 【添加】
POSE_GRAPH.optimization_problem.ceres_solver_options.max_num_iterations = 200          -- 【添加】
POSE_GRAPH.optimization_problem.ceres_solver_options.num_threads = 2                   -- 【添加】

-- 返回配置选项
return options
