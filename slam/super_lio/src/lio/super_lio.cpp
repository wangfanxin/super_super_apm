
#include "lio/super_lio.h"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <optional>
#include <sys/resource.h>
#include <tbb/parallel_for.h>
#include <tbb/blocked_range.h>
#include <tbb/concurrent_vector.h>
#include <tbb/enumerable_thread_specific.h>
#include <vector>


using namespace BASIC;

namespace LI2Sup{

namespace {

struct FloorPlane {
  V3d up;
  double depth;
  size_t support;
};

constexpr double kFloorMinRadiusSquared = 0.36;
constexpr double kFloorInlierDistance = 0.02;
constexpr double kFloorMaxInnovation = 0.30;
constexpr double kFloorTrackRadiusSquared = 36.0;

template <typename PointT, typename Transform>
std::optional<FloorPlane> fitFloor(const pcl::PointCloud<PointT>& scan, const Transform& transform,
                                  double min_z, double max_z, double max_radius_squared) {
  std::vector<V3d> candidates;
  std::vector<double> heights;
  for (const auto& sample : scan.points) {
    const V3 p = transform(V3(sample.x, sample.y, sample.z));
    const double radius2 = p.head<2>().squaredNorm();
    if (p.allFinite() && radius2 >= kFloorMinRadiusSquared && radius2 <= max_radius_squared &&
        p.z() >= min_z && p.z() <= max_z) {
      candidates.push_back(p.cast<double>());
      heights.push_back(p.z());
    }
  }
  if (candidates.size() < 200) {
    return std::nullopt;
  }

  const auto middle = heights.begin() + heights.size() / 2;
  std::nth_element(heights.begin(), middle, heights.end());
  // Reject points away from the dominant height before fitting its plane.
  std::vector<V3d> inliers;
  for (const auto& p : candidates) {
    if (std::abs(p.z() - *middle) <= 0.075) {
      inliers.push_back(p);
    }
  }

  V3d plane = V3d::Zero();  // z = a*x + b*y + c in the provisional leveled frame.
  for (int pass = 0; pass < 2; ++pass) {
    if (inliers.size() < 200) {
      return std::nullopt;
    }
    Eigen::MatrixXd design(inliers.size(), 3);
    Eigen::VectorXd z(inliers.size());
    for (size_t i = 0; i < inliers.size(); ++i) {
      design.row(i) << inliers[i].x(), inliers[i].y(), 1.0;
      z[i] = inliers[i].z();
    }
    plane = design.colPivHouseholderQr().solve(z);
    inliers.clear();
    for (const auto& p : candidates) {
      if (std::abs(p.z() - plane.head<2>().dot(p.head<2>()) - plane.z()) <= kFloorInlierDistance) {
        inliers.push_back(p);
      }
    }
  }

  if (!plane.allFinite() || inliers.size() < 200 || inliers.size() < 0.6 * candidates.size() ||
      plane.head<2>().norm() > std::tan(M_PI / 180.0)) {
    return std::nullopt;
  }

  Eigen::Vector2d center = Eigen::Vector2d::Zero();
  Eigen::Matrix2d second_moment = Eigen::Matrix2d::Zero();
  double squared_error = 0.0;
  for (const auto& p : inliers) {
    const Eigen::Vector2d xy = p.head<2>();
    center += xy;
    second_moment += xy * xy.transpose();
    const double error = p.z() - plane.head<2>().dot(xy) - plane.z();
    squared_error += error * error;
  }
  const double support = static_cast<double>(inliers.size());
  center /= support;
  const Eigen::Matrix2d covariance = second_moment / support - center * center.transpose();
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> spread(covariance, Eigen::EigenvaluesOnly);
  if (spread.info() != Eigen::Success || spread.eigenvalues().minCoeff() < 0.35 * 0.35 ||
      squared_error / support > 0.015 * 0.015) {
    return std::nullopt;
  }

  const V3d normal(-plane.x(), -plane.y(), 1.0);
  return FloorPlane{normal.normalized(), -plane.z() / normal.norm(), inliers.size()};
}

std::optional<FloorPlane> fitLaunchFloor(const LidarData& scan, const M3& imu_rotation) {
  if (!scan.pc) {
    return std::nullopt;
  }
  const auto to_level = [&imu_rotation](const V3& p) -> V3 {
    return imu_rotation * (g_lidar_imu * p);
  };
  auto fit = fitFloor(*scan.pc, to_level, -0.8, -0.08, 9.0);
  if (fit && (fit->depth < 0.10 || fit->depth > 0.65)) {
    fit.reset();
  }
  return fit;
}

}  // namespace

inline bool calc_plane_coeff(const int N, const std::array<V3, 5>& points, std::array<double, 4>& abcd)
{
  Eigen::Vector3d normvec;
  if (N == 5) {
    Eigen::Matrix<double, 5, 3> A;
    Eigen::Matrix<double, 5, 1> b;
    for (int j = 0; j < 5; j++) {
      A.row(j) = points[j].cast<double>();
      b(j) = -1.0;
    }
    normvec = A.colPivHouseholderQr().solve(b);
  }
  else {
    Eigen::Matrix<double, 4, 3> A;
    Eigen::Matrix<double, 4, 1> b;

    for (int j = 0; j < N; j++) {
      A.row(j) = points[j].cast<double>();
      b(j) = -1.0;
    }
    normvec = A.colPivHouseholderQr().solve(b);
  }

  double n = normvec.norm();
  if (n < 1e-6f) return false;

  abcd[3] = 1.0 / n;
  normvec *= abcd[3];
  abcd[0] = normvec[0];
  abcd[1] = normvec[1];
  abcd[2] = normvec[2];
  
  for (int i = 0; i < N; ++i) {
    const V3& p = points[i];
    auto dist = abcd[0] * p(0) + abcd[1] * p(1) + abcd[2] * p(2) + abcd[3];
    if (std::abs(dist) > 0.1) return false;
  }
  return true;
}


inline bool compute_error(
  const std::array<double, 4>& abcd, const V3& point, 
  const float length, scalar& error)
{
  error = abcd[0] * point[0] + abcd[1] * point[1] + abcd[2] * point[2] + abcd[3];
  return length > 81 * error * error;
}


void SuperLIO::init(){
  ivox_.reset(new OctVoxMapType(OctVoxMapType::Options{g_ivox_resolution, g_ivox_capacity}));
  kf_.reset(new ESKF());
  data_wrapper_->setESKF(kf_);
  
  scan_undistort_full_.reset(new PointCloudType());
  ds_undistort_.reset(new PointCloudType());
  world_pc_.reset(new PointCloudType());
  ds_world_.reset(new PointCloudType());

  if(g_save_map){
    point_map_.reset(new PointCloudType());
  }
  
  points_world_v3_.reserve(21000);
  abcd_vec_.resize(20000);
  effect_knn_idxs_.resize(20000);
  voxel_grid_fliter_.setLeafSize(g_voxel_fliter_size);

  state_fn_ = &SuperLIO::stateWaitKFInit;

  LOG(INFO) << GREEN << " ---> [SuperLIO]: initialized." << RESET;
}


void SuperLIO::stateWaitKFInit()
{
  if (kf_init()) {
    state_fn_ = &SuperLIO::stateWaitMapInit;
    LOG(INFO) << GREEN << " ---> [SuperLIO]: KF init done" << RESET;
  }
}

void SuperLIO::stateWaitMapInit()
{
  if (map_init()) {
    kf_->init_ = true;
    state_fn_ = &SuperLIO::stateProcess;
    LOG(INFO) << GREEN << " ---> [SuperLIO]: Map init done" << RESET;
  }
}

void SuperLIO::process(){
  if(!data_wrapper_->sync_measure(measures_)){
    return;
  }
  (this->*state_fn_)();
}


bool SuperLIO::kf_init(){
  static int imu_count = 0;
  static double first_imu_time = 0.0;
  static double last_imu_time = 0.0;
  static V3 mean_gyro = V3::Zero();
  static V3 mean_acce = V3::Zero();
  static LidarData previous_scan;
  static LidarData latest_scan;

  if (measures_.imu.empty()) {
    return false;
  }

  if (g_kf_level_with_launch_floor && measures_.lidar.pc && !measures_.lidar.pc->empty() &&
      (!latest_scan.pc || measures_.lidar.end_time > latest_scan.end_time)) {
    previous_scan = latest_scan;
    latest_scan = measures_.lidar;
  }

  for (const auto& imu : measures_.imu) {
    if (!std::isfinite(imu.secs) || !imu.gyr.allFinite() || !imu.acc.allFinite() ||
        (imu_count > 0 && imu.secs <= last_imu_time)) {
      continue;
    }
    if (imu_count == 0) {
      first_imu_time = imu.secs;
    }
    last_imu_time = imu.secs;
    ++imu_count;
    mean_gyro += (imu.gyr - mean_gyro) / imu_count;
    mean_acce += (imu.acc - mean_acce) / imu_count;
  }

  const double elapsed = last_imu_time - first_imu_time;
  const double accel_norm = mean_acce.norm();
  if (imu_count < 50 || elapsed < g_kf_imu_init_duration_s ||
      !std::isfinite(accel_norm) || accel_norm < 1e-6) {
    return false;
  }

  LOG(INFO) << "[SuperLIO] IMU initialization: " << imu_count << " samples over "
            << elapsed << " s, gyro mean rad/s [" << mean_gyro.transpose()
            << "], accelerometer mean m/s^2 [" << mean_acce.transpose() << "]";

  V3 gravity = - mean_acce * g_gravity_norm / accel_norm;
  V3 ref_gravity(0, 0, - g_gravity_norm);
  M3 init_rot = Quat::FromTwoVectors(gravity, ref_gravity).toRotationMatrix();
  V3 n = init_rot.col(0);
  double yaw = atan2(n(1), n(0));

  M3 R_yaw_inv = Eigen::AngleAxis<scalar>(-yaw, V3::UnitZ()).toRotationMatrix(); 

  M3 rot = g_lidar_robo_yaw * R_yaw_inv * init_rot;
  const float imu_scale = g_gravity_norm / accel_norm;
  V3 accel_bias = V3::Zero();
  if (g_kf_level_with_launch_floor) {
    const auto first = fitLaunchFloor(previous_scan, rot);
    const auto second = fitLaunchFloor(latest_scan, rot);
    previous_scan = {};
    latest_scan = {};
    if (first && second && first->up.dot(second->up) >= std::cos(0.15 * M_PI / 180.0) &&
        std::abs(first->depth - second->depth) <= 0.025) {
      const V3 up = (first->up + second->up).normalized().cast<scalar>();
      rot = Quat::FromTwoVectors(up, V3::UnitZ()).toRotationMatrix() * rot;
      // Keep the parked specific force consistent with the corrected orientation.
      accel_bias = imu_scale * mean_acce + rot.transpose() * ref_gravity;
      LOG(INFO) << "[SuperLIO] Launch floor leveling: "
                << std::atan2(up.head<2>().norm(), up.z()) * 180.0 / M_PI
                << " deg, supports " << first->support << "/" << second->support
                << ", accelerometer bias m/s^2 [" << accel_bias.transpose() << "]";
      if (g_kf_track_level_floor) {
        floor_z_ = g_odom_robo.t_.z() - 0.5 * (first->depth + second->depth);
        LOG(INFO) << "[SuperLIO] Tracking the measured level floor at z=" << *floor_z_ << " m";
      }
    } else {
      LOG(INFO) << "[SuperLIO] IMU gravity retained: no two agreeing launch floor fits"
                << " (valid fits " << static_cast<bool>(first) << "/" << static_cast<bool>(second) << ")";
    }
  }

  ESKF::Options options;
  options.gyro_var_ = g_imu_ng;
  options.acce_var_ = g_imu_na;
  options.bias_gyro_var_ = g_imu_nbg;
  options.bias_acce_var_ = g_imu_nba;
  options.num_iterations_ = g_kf_max_iterations;
  options.quit_eps_ = g_kf_quit_eps;

  kf_->SetInitialConditions(options, mean_gyro, accel_bias, imu_scale, ref_gravity);
  auto state = kf_->GetSysState();
  state.R = SO3(rot);
  state.p = g_odom_robo.t_;        // By default, the robot frame is used as the reference origin.
  state.timestamp = last_imu_time;
  kf_->SetX(state);
  sys_init_pose_ = kf_->GetSE3();
  return true;
}


bool SuperLIO::map_init(){
  frame_num_++;

  std::size_t ptsize = measures_.lidar.pc->size();
  points_world_v3_.resize(ptsize);

  const SE3 transform = sys_init_pose_ * g_lidar_imu;

  tbb::parallel_for(
    tbb::blocked_range<size_t>(0, ptsize),
    [&](const tbb::blocked_range<size_t>& r) {
      for (size_t idx = r.begin(); idx < r.end(); ++idx) {
        auto& point_pcl = measures_.lidar.pc->points[idx];
        V3 point_body(point_pcl.x, point_pcl.y, point_pcl.z);
        points_world_v3_[idx] = transform * point_body;
      }
    }
  );

  ivox_->insert(points_world_v3_);
  kf_->SetLastObsTime(measures_.lidar.end_time);

  // 20 Hz for 1.0 seconds. Integral coverage area > 70%
  if(frame_num_ > 3){
    g_flg_map_init = false;
    return true;
  }
  return false;
}


void SuperLIO::stateProcess(){
  frame_num_++;
  if(g_time_eva){
    time_record_.Evaluate([this](){Propagation_Undistort();}, "[Undistort]");
    time_record_.Evaluate([this]() { DownSample(); }, "[DownSample]");
    time_record_.Evaluate([this]() { Observe(); }, "[Observe]");
    time_record_.Evaluate([this]() { UpdateMap(); }, "[UpdateMap]");
  }else{
    Propagation_Undistort();
    DownSample();
    Observe();
    UpdateMap();
  }
  Output();
  caceData();
}


void SuperLIO::caceData(){
  if(!g_save_map) return;
  auto state = kf_->GetNavState();
  Eigen::Matrix4f transformation = Eigen::Matrix4f::Identity();
  transformation.block<3, 3>(0, 0) = state.R.R_.cast<float>();
  transformation.block<3, 1>(0, 3) = state.p.cast<float>();

  if(g_if_filter){
    pcl::transformPointCloud(*ds_undistort_, *world_pc_, transformation);
  }else{
    pcl::transformPointCloud(*scan_undistort_full_, *world_pc_, transformation);
  }

  static int scan_wait_num = 0;
  if(!world_pc_->empty()){
    *point_map_ += *world_pc_;
    scan_wait_num++;
  }

  if(g_pcd_save_interval < 0) {
    scan_wait_num = 0;
    return;
  }

  static bool rm_PCD_dir = false;
  if(!rm_PCD_dir){
    rm_PCD_dir = true;
    std::string cmd = "rm -rf " + g_save_map_dir + "/PCD";
    [[maybe_unused]] int res;
    res = system(cmd.c_str());
    cmd = "mkdir -p " + g_save_map_dir + "/PCD";
    res = system(cmd.c_str());
  }

  if (point_map_->size() > 0 && scan_wait_num >= g_pcd_save_interval) {
    pcd_index_++;
    std::string map_name(std::string(g_save_map_dir + "/PCD/scans_") + std::to_string(pcd_index_) +
                               std::string(".pcd"));
    LOG(INFO) << GREEN << " ---> current scan saved to /PCD/scans_" << pcd_index_ << "  size:  " << point_map_->size() << RESET;
    pcl::io::savePCDFileBinary(map_name, *point_map_);
    point_map_->clear();
    scan_wait_num = 0;
  }
}


void SuperLIO::ProcessCaceMap(){
  namespace fs = std::filesystem;

  std::string pcd_folder = g_save_map_dir + "/PCD";
  std::string output_map_name = g_save_map_dir + "/" + g_map_name;

  LOG(INFO) << YELLOW << " ---> Merging PCD fragments in: " << pcd_folder << RESET;

  PointCloudType::Ptr merged_map(new PointCloudType());

  int count = 0;
  for (const auto& entry : fs::directory_iterator(pcd_folder)) {
    if (entry.path().extension() == ".pcd" &&
      entry.path().filename().string().find("scans_") != std::string::npos) {
      PointCloudType::Ptr tmp_cloud(new PointCloudType());
      if (pcl::io::loadPCDFile<PointType>(entry.path().string(), *tmp_cloud) == 0) {
        *merged_map += *tmp_cloud;
        count++;
        // LOG(INFO) << GREEN << " ---> Merged: " << entry.path().filename().string() 
        //           << "   size: " << tmp_cloud->size() << RESET;
      } else {
        LOG(WARNING) << RED << " ---> Failed to load: " << entry.path().string() << RESET;
      }
    }
  }

  LOG(INFO) << YELLOW << " ---> Total merged fragments: " << count << RESET;

  PointCloudType filtered_map;

  if(g_if_filter){
    LOG(INFO) << YELLOW << " ---> Downsampling merged map before final save..." << RESET;
    pcl::VoxelGrid<PointType> voxel_filter;
    voxel_filter.setLeafSize(g_map_ds_size, g_map_ds_size, g_map_ds_size);
    
    voxel_filter.setInputCloud(merged_map);
    voxel_filter.filter(filtered_map);
  }else{
    LOG(INFO) << YELLOW << " ---> Not Downsampling merged map before final save..." << RESET;
    filtered_map = *merged_map;
  }
  
  if (filtered_map.size() > 0) {
    filtered_map.width = filtered_map.size();
    filtered_map.height = 1;
    filtered_map.is_dense = false;
  }

  pcl::io::savePCDFileBinary(output_map_name, filtered_map);

  LOG(INFO) << GREEN << " ---> Final map saved to: " << output_map_name << RESET;
  LOG(INFO) << GREEN << " ---> Final map size: " << filtered_map.size() << RESET;
}


void SuperLIO::saveMap(){
  if(!g_save_map) return;
  if(g_pcd_save_interval > 0){
    LOG(INFO) << YELLOW << " ---> Saving last cace ... " << RESET;
    if (point_map_->size() > 0) {
      pcd_index_++;
      std::string map_name(std::string(g_save_map_dir + "/PCD/scans_") + std::to_string(pcd_index_) +
                                 std::string(".pcd"));
      LOG(INFO) << GREEN << " ---> current scan saved to /PCD/scans_" << pcd_index_ << "  size:  " << point_map_->size() << RESET;
      pcl::io::savePCDFileBinary(map_name, *point_map_);
      point_map_->clear();
    }
    LOG(INFO) << GREEN << " ---> Save last cace success. " << RESET;
    LOG(INFO) << YELLOW << " ---> Process cace map ... " << RESET;
    ProcessCaceMap();
    LOG(INFO) << GREEN << " ---> Process cace map success. " << RESET;
    return;
  }

  LOG(INFO) << YELLOW << " ---> Saving map..... " << RESET;
  if(!point_map_->empty()){
    std::string map_name = g_save_map_dir + "/" + g_map_name;
    LOG(INFO) << YELLOW << " ---> Save map to: " << map_name << RESET;
    pcl::VoxelGrid<PointType> voxel_fliter;
    PointCloudType latst_map;
    voxel_fliter.setInputCloud(point_map_);
    voxel_fliter.setLeafSize(g_map_ds_size, g_map_ds_size, g_map_ds_size);
    voxel_fliter.filter(latst_map);
    if(latst_map.size() > 0){
      latst_map.width = latst_map.size();
      latst_map.height = 1;
      latst_map.is_dense = false;
    }
    pcl::io::savePCDFileBinary(map_name, latst_map);
    LOG(INFO) << GREEN << " ---> Save map success. File: " << map_name << RESET;
    LOG(INFO) << GREEN << " ---> Map size: " << latst_map.size() << RESET;
  }
}


inline double get_cpu_time_seconds() {
  struct rusage usage;
  getrusage(RUSAGE_SELF, &usage);
  return usage.ru_utime.tv_sec + usage.ru_utime.tv_usec / 1e6 +
         usage.ru_stime.tv_sec + usage.ru_stime.tv_usec / 1e6;
}


void SuperLIO::Propagation_Undistort(){
  propagate_states_.clear();
  propagate_states_.emplace_back(kf_->GetDynamicState());
  kf_->SetObsTime(measures_.lidar.end_time);
  for (auto &imu : measures_.imu) {
    kf_->Predict(imu);
    propagate_states_.emplace_back(kf_->GetDynamicState());
  }

  static const M3 TLI_R = g_lidar_imu.R_;
  static const V3 TLI_t = g_lidar_imu.t_;
  const SE3 T_end = kf_->GetSE3();
  const M3  R_inv = T_end.R_.transpose();
  const V3  T_end_t = T_end.t_;
  const double start_time = measures_.lidar.start_time;
  auto& raw_pc = measures_.lidar.pc;

  std::size_t ptsize = raw_pc->points.size();
  scan_undistort_full_->resize(ptsize); 

  tbb::parallel_for(
  tbb::blocked_range<size_t>(0, ptsize),
  [&](const tbb::blocked_range<size_t>& r) {
    M3 R_h, R_t; V3 p_h, v_h, acc_t, w_t;
    for (size_t idx = r.begin(); idx < r.end(); ++idx) {  
      auto& pt_full = scan_undistort_full_->points[idx];
      const auto& pt = raw_pc->points[idx];
      pt_full.intensity = pt.intensity;
      double query_time = start_time + pt.offset_time;
      if (query_time > propagate_states_.back().time) {
        V3 raw(pt.x, pt.y, pt.z);
        V3 eigen_point = TLI_R * raw + TLI_t;
        pt_full.x = eigen_point[0];
        pt_full.y = eigen_point[1];
        pt_full.z = eigen_point[2];
        continue;
      }
      auto match_iter = propagate_states_.begin();
      for (auto iter = propagate_states_.begin(); iter != propagate_states_.end(); ++iter) {
        auto next_iter = std::next(iter);
        if (iter->time < query_time && next_iter->time >= query_time) {
          match_iter = iter;
          break;
        }
      }
      auto match_iter_n = std::next(match_iter);
      double dt = match_iter_n->time - match_iter->time;
      double tau = query_time - match_iter->time;
      double s   = tau / dt;
      R_h = match_iter->R;
      R_t = match_iter_n->R;
      p_h = match_iter->p;
      v_h = match_iter->v;
      acc_t = match_iter_n->a;
      w_t = match_iter_n->w;
      M3 R_i = Quat(R_h).slerp(s, Quat(R_t)).toRotationMatrix();
      V3 p_i = p_h + v_h * tau + 0.5 * acc_t * tau * tau;
      V3 t_ei = p_i - T_end_t;
      V3 raw(pt.x, pt.y, pt.z);
      V3 eigen_point = R_inv * (R_i * (TLI_R * raw + TLI_t) + t_ei);
      pt_full.x = eigen_point[0];
      pt_full.y = eigen_point[1];
      pt_full.z = eigen_point[2];
    }
  });
}


void SuperLIO::DownSample(){
  voxel_grid_fliter_.setInputCloud(scan_undistort_full_);
  voxel_grid_fliter_.filter(ds_undistort_);
}


struct ThreadACC{
  M6d HTVH = M6d::Zero();
  V6d HTVr = V6d::Zero();
  ThreadACC(): HTVH(M6d::Zero()), HTVr(V6d::Zero()) {}
};


void SuperLIO::Observe(){
  size_t ptsize = ds_undistort_->size();
  
  static std::vector<float> _lengths;
  points_body_v3_.resize(ptsize);
  _lengths.resize(ptsize);

  effect_knn_num_ = ptsize;
  std::iota(effect_knn_idxs_.begin(), effect_knn_idxs_.begin() + ptsize, 0);

  for(size_t i = 0; i < ptsize; ++i){
    const auto& point_body_pcl = ds_undistort_->points[i];
    points_body_v3_[i] = V3(point_body_pcl.x, point_body_pcl.y, point_body_pcl.z);
    _lengths[i] = points_body_v3_[i].norm();
  }

  std::vector<bool> floor_match;
  if (floor_z_) {
    const SE3 predicted = kf_->GetSE3();
    const double expected_depth = predicted.t_.z() - *floor_z_;
    const auto rotate_to_level = [&predicted](const V3& p) -> V3 { return predicted.R_ * p; };
    const auto floor = fitFloor(*scan_undistort_full_, rotate_to_level,
                                -expected_depth - kFloorMaxInnovation,
                                -expected_depth + kFloorMaxInnovation, kFloorTrackRadiusSquared);
    if (floor && std::abs(floor->depth - expected_depth) <= kFloorMaxInnovation) {
      floor_match.resize(ptsize, false);
      for (size_t idx = 0; idx < ptsize; ++idx) {
        const V3 p = rotate_to_level(points_body_v3_[idx]);
        const double radius_squared = p.head<2>().squaredNorm();
        floor_match[idx] = radius_squared >= kFloorMinRadiusSquared &&
                           radius_squared <= kFloorTrackRadiusSquared &&
                           std::abs(floor->up.dot(p.cast<double>()) + floor->depth) <= kFloorInlierDistance;
      }
    }
  }

  ivox_->reset_max_group();
  int iter_num = 0;

  kf_->UpdateObserve([&, this](const ESKF::KFState &kf_state, M6 &HTVH, V6 &HTVr) {
    const SE3 pose = kf_state.pose;
    const bool need_converge = kf_state.need_converge;
    const M3d R_transpose = (pose.R_.transpose()).cast<double>();

    tbb::enumerable_thread_specific<ThreadACC> tls_acc;

    tbb::parallel_for(
      tbb::blocked_range<size_t>(0, effect_knn_num_),
      [&](const tbb::blocked_range<size_t>& r) {
        KNNHeapType top_K;
        auto& local_acc = tls_acc.local();
        for (size_t r_s = r.begin(); r_s < r.end(); ++r_s) {
          int idx = effect_knn_idxs_[r_s];
          V3& point_body = points_body_v3_[idx];
          V3 point_world = pose * point_body;

          if (!floor_match.empty() && floor_match[idx]) {
            // Ground returns measure the launch plane directly. Keep the usual map match
            // for all other returns and use the same ESKF update for both.
            abcd_vec_[idx] = {0.0, 0.0, 1.0, -*floor_z_};
            effect_mask_[idx] = true;
            effect_knn_mask_[idx] = true;
          } else if(!need_converge){
            top_K.reset();
            ivox_->getTopK(point_world, top_K);
            if(top_K.count < 4){
              effect_mask_[idx] = false;
              effect_knn_mask_[idx] = false;
              continue;
            }
            effect_knn_mask_[idx] = true;
            effect_mask_[idx] = calc_plane_coeff(top_K.count, top_K.points_, abcd_vec_[idx]);
          }

          if(!effect_mask_[idx]) continue;

          auto& abcd = abcd_vec_[idx];
          scalar error;
          if (!floor_match.empty() && floor_match[idx]) {
            error = point_world.z() - *floor_z_;
          } else {
            effect_mask_[idx] = compute_error(abcd, point_world, _lengths[idx], error);
          }
          if(!effect_mask_[idx]) continue;
          
          {
            V3d normvec(abcd[0], abcd[1], abcd[2]);
            V3d nb = R_transpose * normvec;
            V3d point_body_d = point_body.cast<double>();
            V6d J;
            J.head<3>() = point_body_d.cross(nb);
            J.tail<3>() = normvec;
      
            local_acc.HTVH += J * 1000 * J.transpose();
            local_acc.HTVr -= J * 1000 * error;
          }
        }
    });

    M6d sum_HTVH = M6d::Zero();
    V6d sum_HTVr = V6d::Zero();
    for(const auto& local_acc : tls_acc){
      sum_HTVH += local_acc.HTVH;
      sum_HTVr += local_acc.HTVr;
    }
    HTVH = sum_HTVH.cast<scalar>();
    HTVr = sum_HTVr.cast<scalar>();

    if(need_converge) return;

    int _effect_knn_num = 0;
    for(size_t i = 0; i < effect_knn_num_; ++i){
      int idx = effect_knn_idxs_[i];
      if(!effect_knn_mask_[idx]) continue;
      effect_knn_idxs_[_effect_knn_num] = idx;
      _effect_knn_num++;
    }

    // LOG(INFO) << "effect_knn_num_: " << effect_knn_num_ << ", _effect_knn_num: " << _effect_knn_num;
    effect_knn_num_ = _effect_knn_num;

    iter_num++;
  });

  frame_num_++;
}


void SuperLIO::UpdateMap() {
  const size_t ptsize = ds_undistort_->size();
  if (ptsize == 0) return;
  
  last_pose_ = kf_->GetSE3();
  points_world_v3_.resize(ptsize);
  
  const auto R = last_pose_.R_;
  const auto t = last_pose_.t_;
  
  for (size_t i = 0; i < ptsize; ++i) {
    const auto& pt = points_body_v3_[i];
    points_world_v3_[i] = R * pt + t;
  }
  
  ivox_->insert(points_world_v3_);

}


void SuperLIO::Output(){
  auto state = kf_->GetNavState();
  data_wrapper_->pub_odom(state);  

  Eigen::Matrix4f transformation = Eigen::Matrix4f::Identity();
  transformation.block<3, 3>(0, 0) = state.R.R_.cast<float>();
  transformation.block<3, 1>(0, 3) = state.p.cast<float>();

  CloudPtr world_pc(new PointCloudType());
  
  if(g_visual_map){
    static int count = -1;
    count++;
    if(count % g_pub_step != 0){
      return;
    }
    count = 0;
    // ★★★ round 88 guard ★★★
    // `Output()` is called from a TIMER while the lidar callback rebuilds these two clouds on another
    // thread.  When the timer wins the race the cloud is empty, and pcl::transformPointCloud then does
    // an integer 0/0 -> SIGFPE and the whole process dies (3 captured cores, same `div %r9`).
    // The sim-side mitigations (lio.output.pub_step 2, withholding empty scans) only reduced the odds.
    const CloudPtr &src_pc = g_visual_dense ? scan_undistort_full_ : ds_undistort_;
    if (!src_pc || src_pc->empty()) {
      static int n_empty = 0;
      if (n_empty++ < 5) {
        LOG(WARNING) << YELLOW << " ---> [SuperLIO]: empty undistorted cloud at Output(), skipping the "
                     << "world-frame publish (this used to be a SIGFPE)" << RESET;
      }
      return;
    }
    pcl::transformPointCloud(*src_pc, *world_pc, transformation);
    data_wrapper_->pub_cloud_world(world_pc, state.timestamp);
  }
}

void SuperLIO::printTimeRecord(){
  if(!g_time_eva) return;
  time_record_.PrintAll();
}

} // namespace END.
