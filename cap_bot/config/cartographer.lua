-- ================================================================
-- Cartographer 설정 (실제 로봇 — RPLiDAR S2, IMU 없음)
--
-- 시뮬 → 실제 변경점:
--   1. Ceres 가중치: 스캔 매칭 신뢰 ↑, 오도메트리 신뢰 ↓
--   2. 상관 스캔 매처 검색 윈도우 확대
--   3. voxel filter 추가 (S2 고밀도 포인트 처리)
--   4. 루프 클로저 느슨하게 활성화
--   5. 서브맵 스캔 수 소폭 증가 (노이즈 평균화)
-- ================================================================

include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_link",
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.5,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads = 4

-- IMU 없음
TRAJECTORY_BUILDER_2D.use_imu_data = false

-- ================================================================
-- voxel filter — S2 고밀도 포인트를 적절히 솎아냄
-- ================================================================
TRAJECTORY_BUILDER_2D.voxel_filter_size = 0.025
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_length = 0.5
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.min_num_points = 200

-- ================================================================
-- 스캔 매칭 — 실제 오도메트리 오차를 감안해 검색 윈도우 확대
-- ================================================================
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true

TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.2
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(25.)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 1e-1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 1e-1

-- Ceres: 스캔 데이터를 더 신뢰, 오도메트리 의존도 낮춤
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 10.0
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 1.0
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 1.0

-- ================================================================
-- RPLiDAR S2 유효 범위
-- ================================================================
TRAJECTORY_BUILDER_2D.min_range = 0.32
TRAJECTORY_BUILDER_2D.max_range = 25.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 5.0

-- ================================================================
-- 모션 필터 — 살짝 더 자주 스캔 삽입 (IMU 없으므로)
-- ================================================================
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(0.5)
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.05

-- ================================================================
-- 서브맵 — 노이즈 평균화를 위해 스캔 수 소폭 증가
-- ================================================================
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 35
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.05

-- ================================================================
-- 루프 클로저 — 느슨하게 활성화 (거짓 매칭 방지용 높은 임계값)
-- ================================================================
POSE_GRAPH.optimize_every_n_nodes = 90
POSE_GRAPH.constraint_builder.min_score = 0.65
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.7

return options