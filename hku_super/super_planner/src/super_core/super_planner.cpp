/**
* This file is part of SUPER
*
* Copyright 2025 Yunfan REN, MaRS Lab, University of Hong Kong, <mars.hku.hk>
* Developed by Yunfan REN <renyf at connect dot hku dot hk>
* for more information see <https://github.com/hku-mars/SUPER>.
* If you use this code, please cite the respective publications as
* listed on the above website.
*
* SUPER is free software: you can redistribute it and/or modify
* it under the terms of the GNU Lesser General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* SUPER is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU Lesser General Public License
* along with SUPER. If not, see <http://www.gnu.org/licenses/>.
*/

#include <super_core/super_planner.h>
#include <limits>
#include <memory>
#include <cstdlib>
#include <sstream>
#include <super_utils/scope_timer.hpp>
#include <fmt/color.h>

using namespace super_utils;

namespace super_planner {
    namespace {
        struct HorizontalMotion {
            double speed_floor;
            double rms_jerk;
        };

        HorizontalMotion sampleHorizontalMotion(const Trajectory &trajectory, double first, double duration) {
            constexpr double sample_dt = 0.05;
            const int intervals = static_cast<int>(std::ceil(duration / sample_dt));
            double speed_floor_squared = std::numeric_limits<double>::infinity();
            double jerk_sum_squared = 0.0;
            for (int i = 0; i <= intervals; ++i) {
                const double t = first + duration * i / intervals;
                speed_floor_squared = std::min(speed_floor_squared, trajectory.getVel(t).head<2>().squaredNorm());
                const double weight = (i == 0 || i == intervals) ? 0.5 : 1.0;
                jerk_sum_squared += weight * trajectory.getJer(t).head<2>().squaredNorm();
            }
            return {std::sqrt(speed_floor_squared), std::sqrt(jerk_sum_squared / intervals)};
        }

        double firstBlockedBodySample(const rog_map::ROGMap &map, const Config &cfg,
                                      const Trajectory &trajectory, double first, double last,
                                      GridType *block_type = nullptr, bool check_shadow = true,
                                      bool *observed_centerline = nullptr) {
            const double step = std::max(1e-3, std::min(cfg.sample_traj_dt, cfg.traj_clearance_dt));
            const int intervals = std::max(1, static_cast<int>(std::ceil((last - first) / step)));
            const double radius = std::max(0.0, cfg.robot_r - 1e-9);
            const double radius_squared = radius * radius;
            const Vec3f start = trajectory.getPos(first);
            const bool departing = (trajectory.getPos(last) - start).head<2>().squaredNorm() > 1e-8;
            for (int sample = 0; sample <= intervals; ++sample) {
                const double time = first + (last - first) * static_cast<double>(sample) / intervals;
                const Vec3f p = trajectory.getPos(time);
                if (!p.allFinite()) {
                    return time;
                }
                Vec3i center;
                map.probMapPosToGlobalIndex(p, center);
                if (observed_centerline && *observed_centerline) {
                    *observed_centerline = map.getGridType(center) == GridType::KNOWN_FREE;
                }
                Vec3f center_position;
                map.probMapGlobalIndexToPos(center, center_position);
                const Vec3f relative_position = p - center_position;
                for (const auto &neighbor : cfg.body_sample_cells) {
                    if ((neighbor.displacement - relative_position).squaredNorm() >= radius_squared) {
                        continue;
                    }
                    Vec3i cell = center + neighbor.index;
                    const auto type = map.getGridType(cell);
                    const bool occluded = check_shadow && cfg.fixed_goal_altitude && neighbor.index.z() == 0 &&
                        type == GridType::UNKNOWN && map.isUnknownUnderObstacle(cell, 2.0 * (cfg.robot_r + cfg.resolution)) &&
                        (!departing || !path_search::Astar::leavesInitialShadow(
                            map, cell, start, p, trajectory.getVel(time), radius));
                    if (type == GridType::OCCUPIED || type == GridType::OUT_OF_MAP || occluded) {
                        if (block_type) {
                            *block_type = type;
                        }
                        return time;
                    }
                }
            }
            return std::numeric_limits<double>::infinity();
        }

        double minimumBrakeTime(const Config &cfg, double speed) {
            return std::max({cfg.sample_traj_dt, 1.5 * speed / cfg.exp_traj_cfg.max_acc,
                             std::sqrt(6.0 * speed / cfg.exp_traj_cfg.max_jerk)});
        }

        Trajectory brakingTrajectory(const StatePVAJ &pvaj, double duration) {
            const Vec3f v = pvaj.col(1);
            const Vec3f a = pvaj.col(2);
            const double t2 = duration * duration;
            Eigen::Matrix<double, 3, 8> coefficients = Eigen::Matrix<double, 3, 8>::Zero();
            // Integrate cubic velocity matching the current P/V/A and ending at zero V/A.
            coefficients.col(7) = pvaj.col(0);
            coefficients.col(6) = v;
            coefficients.col(5) = 0.5 * a;
            coefficients.col(4) = -v / t2 - (2.0 / (3.0 * duration)) * a;
            coefficients.col(3) = (0.5 / (t2 * duration)) * v + (0.25 / t2) * a;
            Trajectory trajectory;
            trajectory.emplace_back(duration, coefficients);
            return trajectory;
        }

        Trajectory findClearBrake(const rog_map::ROGMap &map, const Config &cfg,
                                  const StatePVAJ &state) {
            const Vec3f velocity = state.col(1);
            const double speed_squared = velocity.squaredNorm();
            const double acceleration_dot_velocity = state.col(2).dot(velocity);
            // At normalized time u, the brake's speed projected on its initial
            // velocity is (1-u)^2 times a linear function. At u=1 its factor
            // is 3*|v|^2 + T*a.dot(v). A longer brake would move backwards.
            const double max_duration = acceleration_dot_velocity < 0.0
                ? -3.0 * speed_squared / acceleration_dot_velocity
                : std::numeric_limits<double>::infinity();
            double duration = std::min(minimumBrakeTime(cfg, std::sqrt(speed_squared)), max_duration);
            for (int attempt = 0; attempt < 8 && duration >= cfg.sample_traj_dt; ++attempt) {
                Trajectory trial = brakingTrajectory(state, duration);
                const double jerk = std::max(trial.getJer(0.0).norm(), trial.getJer(duration).norm());
                if (trial.getMaxAccRate() <= cfg.exp_traj_cfg.max_acc + 1e-6 &&
                    jerk <= cfg.exp_traj_cfg.max_jerk + 1e-6) {
                    if (!std::isfinite(firstBlockedBodySample(map, cfg, trial, 0.0, duration))) {
                        return trial;
                    }
                    break;
                }
                if (duration >= max_duration) {
                    break;
                }
                duration = std::min(1.25 * duration, max_duration);
            }
            return {};
        }

        // Retiming a curved prefix keeps the route around the same side of a
        // post. The time law begins at unit speed and ends with zero speed
        // and acceleration. Fit P/V/A at each knot of that retimed curve.
        Trajectory brakeOnGuide(const Trajectory &path, double elapsed, double duration) {
            const int pieces = std::max(2, int(std::ceil(duration / 0.16)));
            const double h = duration / pieces;
            StatePVAJ prev = path.getState(elapsed);
            Trajectory result;
            for (int i = 1; i <= pieces; ++i) {
                const double u = double(i) / pieces;
                const double advance = duration * u * (1.0 - u * u + 0.5 * u * u * u);
                const double v = (1.0 - u) * (1.0 - u) * (1.0 + 2.0 * u);
                const double a = -6.0 * u * (1.0 - u) / duration;
                StatePVAJ next = path.getState(elapsed + advance);
                next.col(2) = v * v * next.col(2) + a * next.col(1);
                next.col(1) *= v;
                const Vec3f dp = next.col(0) - prev.col(0) - h * prev.col(1) - 0.5 * h*h * prev.col(2);
                const Vec3f dv = h * (next.col(1) - prev.col(1) - h * prev.col(2));
                const Vec3f da = h*h * (next.col(2) - prev.col(2));
                Eigen::Matrix<double, 3, 8> c = Eigen::Matrix<double, 3, 8>::Zero();
                c.col(7) = prev.col(0);
                c.col(6) = prev.col(1);
                c.col(5) = 0.5 * prev.col(2);
                c.col(4) = (10*dp - 4*dv + 0.5*da) / std::pow(h, 3);
                c.col(3) = (-15*dp + 7*dv - da) / std::pow(h, 4);
                c.col(2) = (6*dp - 3*dv + 0.5*da) / std::pow(h, 5);
                result.emplace_back(h, c);
                prev = next;
            }
            return result;
        }

        double maxBrakeJerk(const Trajectory &stop) {
            double bound = 0.0;
            for (int i = 0; i < stop.getPieceNum(); ++i) {
                const auto &piece = stop[i];
                const double t = piece.getDuration();
                // The three Bernstein control points bound the quadratic jerk.
                const Vec3f j0 = piece.getJer(0.0), j1 = piece.getJer(t);
                const Vec3f mid = 2.0 * piece.getJer(0.5*t) - 0.5*(j0 + j1);
                bound = std::max({bound, j0.norm(), mid.norm(), j1.norm()});
            }
            return bound;
        }

        Trajectory findClearGuideBrake(const rog_map::ROGMap &map, const Config &cfg,
                                       const Trajectory &path, double elapsed, double blocked,
                                       double jerk_limit) {
            // A guide brake of duration T only consumes T/2 of the old path.
            const double available = std::min(path.getTotalDuration(), blocked) - elapsed;
            const double nominal = minimumBrakeTime(cfg, path.getVel(elapsed).norm());
            Trajectory stop;
            double best_jerk = std::numeric_limits<double>::infinity();
            for (double t = std::min(2.0 * (available - cfg.sample_traj_dt), 3.0 * nominal);
                 t >= 0.15; t *= 0.80) {
                auto trial = brakeOnGuide(path, elapsed, t);
                const double jerk = maxBrakeJerk(trial);
                if (jerk > jerk_limit + 1e-6 || trial.getMaxAccRate() > cfg.exp_traj_cfg.max_acc + 1e-6 ||
                    std::isfinite(firstBlockedBodySample(map, cfg, trial, 0.0, t))) {
                    continue;
                }
                if (jerk <= cfg.exp_traj_cfg.max_jerk + 1e-6) {
                    return trial;
                }
                if (jerk < best_jerk) {
                    best_jerk = jerk;
                    stop = std::move(trial);
                }
            }
            return stop;
        }

        Trajectory recoveryBrake(const rog_map::ROGMap &map, const Config &cfg,
                                 const Trajectory &path, double elapsed, double blocked,
                                 bool &clear) {
            const StatePVAJ state = path.getState(elapsed);
            auto stop = findClearBrake(map, cfg, state);
            if (stop.empty()) {
                // A late observation may need emergency jerk to stop within the clear corridor.
                stop = findClearGuideBrake(map, cfg, path, elapsed, blocked, cfg.emergency_max_jerk);
            }
            clear = !stop.empty();
            if (clear) {
                return stop;
            }
            const double nominal = minimumBrakeTime(cfg, state.col(1).norm());
            // With no viable curved prefix, use the shortest clear tangent
            // stop within the acceleration envelope. Never extend a blocked
            // stopping path in an attempt to postpone a predicted impact.
            const double fastest = std::max(0.12, 1.5 * state.col(1).norm() / cfg.exp_traj_cfg.max_acc);
            for (double t = fastest; t <= 2.0 * nominal; t *= 1.18) {
                auto trial = brakingTrajectory(state, t);
                if (trial.getMaxAccRate() > std::max(cfg.exp_traj_cfg.max_acc, state.col(2).norm()) + 1e-6) {
                    continue;
                }
                if (maxBrakeJerk(trial) > cfg.emergency_max_jerk + 1e-6) {
                    continue;
                }
                if (stop.empty()) {
                    stop = trial;
                }
                if (!std::isfinite(firstBlockedBodySample(map, cfg, trial, 0.0, t))) {
                    clear = true;
                    return trial;
                }
            }
            return stop.empty() ? brakingTrajectory(state, nominal) : stop;
        }
    }

    SuperPlanner::SuperPlanner
            (const std::string &cfg_path,
             const ros_interface::RosInterface::Ptr &ros_ptr,
             const rog_map::ROGMapROS::Ptr &map_ptr
            ) : cfg_(Config(cfg_path)), ros_ptr_(ros_ptr), map_ptr_(map_ptr) {

        ros_ptr_->setResolution(cfg_.resolution);
        ros_ptr_->setVisualizationEn(cfg_.visualization_en);
        exp_traj_opt_ = std::make_shared<traj_opt::ExpTrajOpt>(cfg_.exp_traj_cfg, ros_ptr_);
        if (cfg_.fixed_goal_altitude && (cfg_.exp_traj_cfg.pos_constraint_type != 1 || cfg_.backup_traj_en)) {
            throw std::invalid_argument("fixed_goal_altitude requires direct-coordinate MINCO and backup_traj_en=false");
        }
        exp_traj_opt_->SetFixedAltitude(cfg_.fixed_goal_altitude);
        back_traj_opt_ = std::make_shared<traj_opt::BackupTrajOpt>(cfg_.back_traj_cfg, ros_ptr_);
        yaw_traj_opt_ = std::make_shared<traj_opt::YawTrajOpt>(cfg_.yaw_dot_max, cfg_.yaw_tangent_tracking);
        const auto &rog_map_cfg = map_ptr_->getMapConfig();
        astar_ptr_ = std::make_shared<path_search::Astar>(cfg_path, ros_ptr_, map_ptr_);
        astar_ptr_->setBodyClearance(cfg_.robot_r, cfg_.fixed_goal_altitude &&
                                    cfg_.traj_clearance_check_mode >= 2 &&
                                    rog_map_cfg.inflation_resolution * rog_map_cfg.inflation_step < cfg_.robot_r);
        cg_ptr_ = std::make_shared<CorridorGenerator>(ros_ptr_, map_ptr_, cfg_.corridor_bound_dis,
                                                      cfg_.corridor_line_max_length,
                                                      cfg_.resolution, rog_map_cfg.virtual_ground_height,
                                                      rog_map_cfg.virtual_ceil_height,
                                                      cfg_.robot_r,
                                                      cfg_.obs_skip_num,
                                                      cfg_.iris_iter_num,
                                                      cfg_.frontend_in_known_free);
        cg_ptr_->SetLineNeighborList(cfg_.seed_line_neighbour);


        time_consuming_.resize(8);

        /// WHTF-CONFIG-LOAD (Phase 1, 2026-11-27): print the flags that Phase 1 relies on, so a flight log
        /// proves the config file was really loaded (a silent "flag did nothing" is the worst failure mode).
        std::cout << " -- [SUPER] CONFIG: general_bc=" << (cfg_.general_bc_en ? 1 : 0)
                  << " keep_old_goal_guide=" << (cfg_.keep_old_goal_guide ? 1 : 0)
                  << " handover=" << cfg_.handover_policy
                  << " guide_cache=" << (cfg_.guide_cache_en ? 1 : 0)
                  << " hot_start=" << (cfg_.hot_start_en ? 1 : 0)
                  << " hot_ratio=" << cfg_.hot_start_vel_ratio
                  << " pva_tail_len=" << cfg_.pva_tail_len
                  << " pva_tail_adaptive=" << (cfg_.pva_tail_adaptive ? 1 : 0)
                  << " receding_dis=" << cfg_.receding_dis
                  << " max_vel=" << maxVelEff() << std::endl;

        robot_state_.rcv = false;
        planner_process_start_WT_ = ros_ptr_->getSimTime();
        fov_checker_ = std::make_shared<FOVChecker>(FOVType::OMNI,
                                                    -1.0,
                                                    -35.0,
                                                    35.0);

        const int neighbor_step = floor(cfg_.robot_r / cfg_.resolution);
        astar_ptr_->setFineInfNeighbors(neighbor_step);
    }

    RET_CODE
    SuperPlanner::PlanFromRest(const Vec3f &goal_p,
                               const double &goal_yaw,
                               const bool &new_goal,
                               const Vec3f &goal_v,
                               const Vec3f &goal_a,
                               const Vec3f &via_p,
                               const bool &has_via) {
        std::lock_guard<std::mutex> guard(replan_lock_);
        last_preference_hold_time_ = -1.0;
        latest_replan.reset();
        latest_replan.setGoal(goal_p, goal_yaw, robot_state_);
        if (robot_state_.rcv == false) {
            ros_ptr_->warn(" -- [SUPER] in [PlanFromRest]: No odom, force return.");
            latest_replan.setRetCode(SUPER_RET_CODE::SUPER_NO_ODOM);
            return FAILED;
        }
        setPlanningGoal(goal_p);
        gi_.goal_yaw = goal_yaw;
        gi_.goal_v = goal_v;
        gi_.goal_a = goal_a;
        gi_.new_goal = new_goal;
        gi_.goal_valid = true;
        gi_.via_p = via_p;
        gi_.has_via = has_via;
        vec_Vec3f viz_pts{goal_p, robot_state_.p};

        {
            TimeConsuming t_viz("viz goal path", false);
            ros_ptr_->vizGoalPath(viz_pts);
            time_consuming_[VISUALIZATION] += t_viz.stop();
        }


        /// 1) First, shift the start_point to free space.
        Vec3f start = robot_state_.p;
        start_from_held_command_ = false;
        if (cfg_.stop_at_trajectory_end) {
            cmd_traj_info_.lock();
            const double duration = cmd_traj_info_.getTotalDuration();
            if (duration > 0.0 && ros_ptr_->getSimTime() >= cmd_traj_info_.getStartWallTime() + duration) {
                const Vec3f end = cmd_traj_info_.posTraj().getPos(duration);
                const double yaw = cmd_traj_info_.getYaw(duration)[0];
                if (std::isfinite(yaw) && map_ptr_->insideLocalMap(end) &&
                    map_ptr_->getGridType(end) != GridType::OCCUPIED &&
                    (cfg_.traj_clearance_check_mode < 2 ||
                     !std::isfinite(firstBlockedBodySample(*map_ptr_, cfg_, cmd_traj_info_.posTraj(), duration, duration,
                                                           nullptr, false))) &&
                    (!cfg_.fixed_goal_altitude || std::abs(end.z() - goal_p.z()) < 1e-6)) {
                    start = end;
                    held_yaw_ = yaw;
                    start_from_held_command_ = true;
                }
            }
            cmd_traj_info_.unlock();
        }
        if (cfg_.fixed_goal_altitude) {
            start.z() = goal_p.z();
        }

        Vec3f local_star_pt = start;
        const bool start_clear = cfg_.fixed_goal_altitude
            ? (map_ptr_->insideLocalMap(start) && map_ptr_->getGridType(start) != GridType::OCCUPIED)
            : map_ptr_->getNearestCellNot(GridType::OCCUPIED, start, local_star_pt, 3.0);
        if (!start_clear) {
            ros_ptr_->error(
                    " -- [SUPER] in [PlanFromRest] Local start point is deeply occupied, which should not happened.");
            latest_replan.setRetCode(SUPER_RET_CODE::SUPER_NO_START_POINT);
            return FAILED;
        }
        latest_replan.setLocalStartP(local_star_pt);

        /// 2) Generate Exp traj
        ExpTraj exp_traj_info;
        BackupTraj back_traj_info;
        last_exp_traj_info_.setEmpty();
        local_start_p_ = local_star_pt;
        RET_CODE exp_ret_code = generateExpTraj(last_exp_traj_info_, exp_traj_info);
        //GenerateRestToRestExpTraj(local_star_pt, exp_traj_info);
        if (exp_ret_code == FAILED) {
            ros_ptr_->warn(" -- [SUPER] in [PlanFromRest] GenerateExpTrajectory failed with {}.",
                           RET_CODE_STR[exp_ret_code].c_str());
            return FAILED;
        } else {
            ros_ptr_->info(" -- [SUPER] in [PlanFromRest] GenerateExpTrajectory SUCCESS.");
        }

        auto log_commit = [&](const char *where, int backup_rc) {
            double T = cmd_traj_info_.getTotalDuration();
            Vec3f e = cmd_traj_info_.getPos(T);
            std::cout << " -- [SUPER] COMMIT sim=" << ros_ptr_->getSimTime() << " " << where << " total=" << T
                      << " end=(" << e.transpose() << ") backup_rc=" << backup_rc << std::endl;
        };
        if (!cfg_.backup_traj_en) {
            // 2026-11-28 review P0-2: backup_traj_en used to be a DEAD parameter; the backup was
            // optimised unconditionally and, on success, the committed trajectory was truncated to
            // "old prefix + brake segment", which is what lets a failed replan chain leave a short
            // committed trajectory that expires mid-leg (rest2rest from a moving state).
            cmd_traj_info_.setTrajectory(exp_traj_info);
            last_exp_traj_info_ = exp_traj_info;
            robot_on_backup_traj_ = false;
            gi_.new_goal = false;
            latest_replan.setRetCode(SUPER_RET_CODE::SUPER_SUCCESS_NO_BACKUP);
            log_commit("rest2rest(no-backup)", -1);
            return SUCCESS;
        }
        back_traj_info.setEmpty();
        RET_CODE back_ret_code = generateBackupTrajectory(exp_traj_info, back_traj_info);;

        if (back_ret_code == SUCCESS) {
            if (cfg_.print_log) {
                ros_ptr_->info(" -- [SUPER] in [PlanFromRest] generateBackupTrajectory SUCCESS.");
            }

            cmd_traj_info_.setTrajectory(exp_traj_info, back_traj_info);
            last_exp_traj_info_ = exp_traj_info;
            robot_on_backup_traj_ = false;
            gi_.new_goal = false;
            log_commit("rest2rest(backup)", static_cast<int>(back_ret_code));

            // For visualization
            {
                TimeConsuming t_viz("viz goal VisualizeCommitTrajectory", false);
                ros_ptr_->vizCommittedTraj(cmd_traj_info_.posTraj(), cmd_traj_info_.getBackupTrajStartTT());
                time_consuming_[VISUALIZATION] += t_viz.stop();
                latest_replan.setRetCode(SUPER_RET_CODE::SUPER_SUCCESS_WITH_BACKUP);
            }

            return SUCCESS;
        } else if (back_ret_code == FINISH || back_ret_code == NO_NEED) {
            if (cfg_.print_log) {
                ros_ptr_->info(" -- [SUPER] in [PlanFromRest] generateBackupTrajectory Finish or NO_NEED.");
            }
            robot_on_backup_traj_ = false;
            cmd_traj_info_.setTrajectory(exp_traj_info);
            last_exp_traj_info_ = exp_traj_info;
            gi_.new_goal = false;
            log_commit("rest2rest(free)", static_cast<int>(back_ret_code));

            // For visualization
            TimeConsuming t_viz("viz goal VisualizeCommitTrajectory", false);
            {
                ros_ptr_->vizCommittedTraj(cmd_traj_info_.posTraj(), -1);
                time_consuming_[VISUALIZATION] += t_viz.stop();
            }
            latest_replan.setRetCode(SUPER_RET_CODE::SUPER_SUCCESS_NO_BACKUP);
            return SUCCESS;
        }
        ros_ptr_->warn(" -- [SUPER] in [PlanFromRest] generateBackupTrajectory return [{}], force return",
                       RET_CODE_STR[back_ret_code].c_str());
        return FAILED;
    }


    RET_CODE
    SuperPlanner::ReplanOnce(const Vec3f &goal_p,
                             const double &goal_yaw,
                             const bool &new_goal,
                             const Vec3f &goal_v,
                             const Vec3f &goal_a,
                             const Vec3f &via_p,
                             const bool &has_via,
                             bool *brake_committed) {
        TimeConsuming replan_total_t("ReplanOnce", false);
        std::lock_guard<std::mutex> guard(replan_lock_);

        setPlanningGoal(goal_p);
        gi_.goal_yaw = goal_yaw;
        gi_.goal_v = goal_v;
        gi_.goal_a = goal_a;
        gi_.new_goal = new_goal;
        gi_.goal_valid = true;
        gi_.via_p = via_p;
        gi_.has_via = has_via;
        latest_replan.reset();
        latest_replan.setGoal(goal_p, goal_yaw, robot_state_);

        vec_Vec3f viz_pts{goal_p, robot_state_.p};

        {
            TimeConsuming t_viz("tviz", false);
            ros_ptr_->vizGoalPath(viz_pts);
            time_consuming_[VISUALIZATION] += t_viz.stop();
        }


        const double decision_time = ros_ptr_->getSimTime();
        const double old_start = cmd_traj_info_.getStartWallTime();
        const double old_duration = cmd_traj_info_.getTotalDuration();
        const double elapsed = std::clamp(decision_time - old_start, 0.0, old_duration);
        double blocked = std::numeric_limits<double>::infinity();
        double stopping_horizon = 0.0;
        if (cfg_.traj_clearance_check_mode >= 2 && elapsed < old_duration) {
            const StatePVAJ current = cmd_traj_info_.posTraj().getState(elapsed);
            const double brake_time = minimumBrakeTime(cfg_, current.col(1).norm())
                                      + 4.0 * current.col(2).norm() / cfg_.exp_traj_cfg.max_jerk;
            stopping_horizon = cfg_.replan_forward_dt + brake_time;
            blocked = firstBlockedBodySample(*map_ptr_, cfg_, cmd_traj_info_.posTraj(), elapsed, old_duration);
        }
        if (gi_.new_goal || std::isfinite(blocked)) {
            last_preference_hold_time_ = -1.0;
        }
        const auto recover = [&](RET_CODE otherwise) {
            if (!std::isfinite(blocked)) {
                return otherwise;
            }

            const double now = ros_ptr_->getSimTime();
            const double time = std::clamp(now - old_start, 0.0, old_duration);
            if (blocked - time > stopping_horizon) {
                // Keep the clear prefix while the next replan searches for a detour.
                return NO_NEED;
            }
            bool clear = false;
            Trajectory stop = recoveryBrake(*map_ptr_, cfg_, cmd_traj_info_.posTraj(), time, blocked, clear);
            const double duration = stop.getTotalDuration();
            if (!clear) {
                ros_ptr_->error(" -- [SUPER] COMMITTED-BRAKE: no verified full stop, braking continuously "
                                "(occupied sample in {:.2f} s).", old_start + blocked - now);
            } else {
                ros_ptr_->warn(" -- [SUPER] COMMITTED-BRAKE: replacing occupied path with a {:.2f} s stop "
                               "(occupied sample in {:.2f} s).", duration, old_start + blocked - now);
            }
            Trajectory stop_yaw = brakingTrajectory(cmd_traj_info_.getYawState(time), duration);
            ExpTraj braking;
            braking.setTrajectory(now, stop, stop_yaw);
            braking.setRecoveryStopTime(0.0);
            cmd_traj_info_.setTrajectory(braking);
            last_exp_traj_info_ = std::move(braking);
            if (brake_committed) {
                *brake_committed = true;
            }
            return SUCCESS;
        };
        if (old_start + blocked <= decision_time + cfg_.replan_time_limit) {
            return recover(FAILED);
        }

        // A corridor-backed fallback can also end in a recovery stop. Search
        // from the committed splice PVA, without reusing the braking suffix as a guide.
        const double recovery_stop = last_exp_traj_info_.getRecoveryStopTime();
        const bool recovering = cfg_.traj_clearance_check_mode >= 2 && recovery_stop >= 0.0;
        const bool taking_over_clear_brake = recovering && !std::isfinite(blocked) &&
            old_duration - elapsed > cfg_.replan_forward_dt &&
            decision_time + cfg_.replan_forward_dt >= last_exp_traj_info_.getStartWallTime() + recovery_stop;

        // Finish a clear, imminent passage on the committed trajectory. An
        // unrelated re-optimization here can replace the last turn by a loop.
        // Use the checked stop duration as the approach window and recheck the
        // committed body clearance on every tick.
        const double goal_passage = last_exp_traj_info_.getGoalPassageTime();
        const double passage_window = cfg_.replan_forward_dt +
            (cfg_.traj_clearance_check_mode >= 2
                ? std::max(0.0, last_exp_traj_info_.getTotalDuration() - goal_passage) : 0.0);
        if (!gi_.new_goal && !std::isfinite(blocked) && hasCommittedGoalPassage() &&
            elapsed + passage_window >= goal_passage) {
            return NO_NEED;
        }

        // Let a newly committed or explicitly retained same-leg reference run
        // before solving again. Clearance is still checked on every tick.
        const double commit_interval = 2.0 * cfg_.replan_forward_dt;
        const bool just_committed = cfg_.fixed_goal_altitude && elapsed < commit_interval;
        const bool just_retained = last_preference_hold_time_ >= old_start &&
                                   decision_time - last_preference_hold_time_ < commit_interval;
        if (!gi_.new_goal && !std::isfinite(blocked) && (just_committed || just_retained) &&
            old_duration - elapsed > commit_interval) {
            return NO_NEED;
        }

        /// 1) Replan EXP traj
        ExpTraj exp_traj_info;
        TimeConsuming t_exp("t_exp", false);
        RET_CODE exp_ret_code = generateExpTraj(last_exp_traj_info_, exp_traj_info, recovering || std::isfinite(blocked));
        time_consuming_[GENERATE_EXP_TRAJ] = t_exp.stop();

        if (taking_over_clear_brake && exp_ret_code != SUCCESS) {
            return NO_NEED;
        }
        if (exp_ret_code == FAILED) {
            ros_ptr_->warn(" -- [SUPER] in [ReplanOnce]: GenerateExpTrajectory failed, force return");
            return recover(FAILED);
        } else if (exp_ret_code == NEW_TRAJ) {
            if (cfg_.print_log) {
                ros_ptr_->info(" -- [SUPER] in [ReplanOnce]: Last epx traj end, switch to new traj.");
            }
            return recover(NEW_TRAJ);
        } else if (exp_ret_code == EMER) {
            ros_ptr_->warn(" -- [SUPER] in [ReplanOnce]: Replan failed, switch to emer.");
            return recover(EMER);
        } else if (exp_ret_code == SUCCESS) {
            if (cfg_.print_log) {
                ros_ptr_->info(" -- [SUPER] in [ReplanOnce]: Replan a new exp traj success.");
            }
        } else if (exp_ret_code == NO_NEED) {
            if (cfg_.print_log)
                ros_ptr_->info(" -- [SUPER] in [ReplanOnce]: No need to replan a new exp traj, use last one.");
            return recover(NO_NEED);
        }

        const double candidate_passage = exp_traj_info.getGoalPassageTime();
        if (taking_over_clear_brake) {
            const auto &candidate = exp_traj_info.posTraj();
            const double old_stop_on_candidate = old_start + old_duration - exp_traj_info.getStartWallTime();
            const double candidate_end = candidate.getTotalDuration();
            const bool reaches_goal = exp_traj_info.connectedToGoal() &&
                (!requiresGoalPassage(gi_.goal_v, gi_.goal_a) || candidate_passage >= 0.0);
            // An incomplete detour must still be moving past the old stop time,
            // and take the vehicle beyond the position where it would have stopped.
            const bool extends_past_stop = candidate_end > old_stop_on_candidate + cfg_.replan_forward_dt &&
                candidate.getVel(old_stop_on_candidate).norm() * cfg_.replan_forward_dt >= cfg_.resolution &&
                (candidate.getPos(candidate_end) - cmd_traj_info_.getPos(old_duration)).norm() >= 2.0 * cfg_.resolution;
            if (exp_traj_info.getRecoveryStopTime() >= 0.0 || (!reaches_goal && !extends_past_stop)) {
                return NO_NEED;
            }
        }
        // Compare two checked passages for the same goal. A new mission target
        // or an occupied incumbent always goes through the regular safety logic.
        bool candidate_needs_clearance_refresh = taking_over_clear_brake;
        if (cfg_.traj_clearance_check_mode >= 2 && !gi_.new_goal && !recovering &&
            !std::isfinite(blocked) && hasCommittedGoalPassage() && candidate_passage >= 0.0) {
            const double old_goal_time = last_exp_traj_info_.getStartWallTime() + goal_passage;
            const double old_passage = old_goal_time - old_start;
            const double candidate_start = exp_traj_info.getStartWallTime();
            const double splice_time = candidate_start + cfg_.replan_forward_dt;
            const double delay = candidate_start + candidate_passage - old_goal_time;
            const double window = std::min(1.0, std::min(old_goal_time, candidate_start + candidate_passage) - splice_time);
            if (old_passage > elapsed && old_passage <= old_duration && splice_time < old_goal_time &&
                ros_ptr_->getSimTime() < splice_time && replan_total_t.stop() <= cfg_.replan_time_limit) {
                TimeConsuming compare_t("trajectory preference", false);
                bool keep_incumbent = delay > cfg_.replan_forward_dt;
                const bool protect_near_passage = keep_incumbent && old_passage - elapsed <= 2.0 * passage_window;
                if (std::abs(delay) <= cfg_.replan_forward_dt && window >= 0.5) {
                    // Sample the same future wall-clock interval, before either
                    // passage and its appended stopping tail.
                    constexpr double speed_margin = 0.10;
                    constexpr double jerk_margin = 0.25;
                    const auto old_motion = sampleHorizontalMotion(cmd_traj_info_.posTraj(), splice_time - old_start, window);
                    const auto new_motion = sampleHorizontalMotion(exp_traj_info.posTraj(), cfg_.replan_forward_dt, window);
                    const double speed_gain = new_motion.speed_floor - old_motion.speed_floor;
                    const double jerk_gain = old_motion.rms_jerk - new_motion.rms_jerk;
                    const bool improves_speed = speed_gain >= speed_margin && jerk_gain >= -jerk_margin;
                    const bool improves_jerk = jerk_gain >= jerk_margin && speed_gain >= -speed_margin;
                    keep_incumbent = !improves_speed && !improves_jerk;
                    const double compare_us = 1e6 * compare_t.stop();
                    ros_ptr_->info(" -- [SUPER] TRAJ-PREFERENCE: speed floor change {:+.2f} m/s, "
                                   "jerk RMS reduction {:+.2f} m/s^3, comparison {:.1f} us.",
                                   speed_gain, jerk_gain, compare_us);
                }
                if (keep_incumbent) {
                    // ROG-Map can update while the candidate is being solved.
                    // Refresh clearance only when the comparison would veto a switch.
                    TimeConsuming clearance_t("retained trajectory clearance", false);
                    const double now_relative = std::clamp(ros_ptr_->getSimTime() - old_start, elapsed, old_duration);
                    bool observed_centerline = true;
                    blocked = firstBlockedBodySample(*map_ptr_, cfg_, cmd_traj_info_.posTraj(), now_relative, old_duration,
                                                     nullptr, true, &observed_centerline);
                    candidate_needs_clearance_refresh = std::isfinite(blocked);
                    const double clearance_ms = 1e3 * clearance_t.stop();
                    if (!std::isfinite(blocked) && (observed_centerline || protect_near_passage)) {
                        last_preference_hold_time_ = decision_time;
                        ros_ptr_->info(" -- [SUPER] TRAJ-PREFERENCE: kept clear trajectory (candidate passage delay "
                                       "{:+.2f} s, clearance {:.2f} ms).", delay, clearance_ms);
                        return NO_NEED;
                    }
                    if (!std::isfinite(blocked)) {
                        ros_ptr_->info(" -- [SUPER] TRAJ-PREFERENCE: no veto on unobserved centerline (clearance {:.2f} ms).",
                                       clearance_ms);
                    }
                }
            }
        }

        {
            TimeConsuming t_viz("tviz", false);
            ros_ptr_->vizYawTraj(exp_traj_info.posTraj(), exp_traj_info.yawTraj());
            time_consuming_[VISUALIZATION] += t_viz.stop();
        }


        auto log_commit = [&](const char *where, int backup_rc) {
            double T = cmd_traj_info_.getTotalDuration();
            Vec3f e = cmd_traj_info_.getPos(T);
            std::cout << " -- [SUPER] COMMIT sim=" << ros_ptr_->getSimTime() << " " << where
                      << " splice_at=" << (cmd_traj_info_.getStartWallTime() + cfg_.replan_forward_dt) << " total=" << T
                      << " end=(" << e.transpose() << ") backup_rc=" << backup_rc << std::endl;
            if (taking_over_clear_brake) {
                const double splice_time = cmd_traj_info_.getStartWallTime() + cfg_.replan_forward_dt;
                ros_ptr_->info(" -- [SUPER] BRAKE-HANDOVER: detour spliced at {:.3f}, {:.2f} m/s, {:.2f} s before the old stop.",
                               splice_time, cmd_traj_info_.posTraj().getVel(cfg_.replan_forward_dt).norm(),
                               old_start + old_duration - splice_time);
            }
        };
        const auto can_commit = [&]() {
            // WHTF-REPLAN-TIME-LIMIT: compute time and the splice deadline are independent.
            const double replan_dt = replan_total_t.stop();
            if (replan_dt > cfg_.replan_time_limit) {
                ros_ptr_->warn(" -- [SUPER] Replan too slow ({} s > {} s).", replan_dt, cfg_.replan_time_limit);
                return false;
            }
            const double splice_wt = exp_traj_info.getStartWallTime() + cfg_.replan_forward_dt;
            if (ros_ptr_->getSimTime() >= splice_wt) {
                ros_ptr_->warn(" -- [SUPER] Replan missed its splice deadline (compute {:.3f} s).", replan_dt);
                return false;
            }
            if (cfg_.traj_clearance_check_mode >= 2) {
                const double now_relative = std::max(0.0, ros_ptr_->getSimTime()
                                                           - exp_traj_info.getStartWallTime());
                const double checked_end = candidate_needs_clearance_refresh ? exp_traj_info.getTotalDuration()
                                                                             : cfg_.replan_forward_dt;
                const double occupied_time = firstBlockedBodySample(
                    *map_ptr_, cfg_, exp_traj_info.posTraj(), now_relative, checked_end);
                if (std::isfinite(occupied_time)) {
                    if (occupied_time <= cfg_.replan_forward_dt) {
                        blocked = exp_traj_info.getStartWallTime() + occupied_time - old_start;
                        ros_ptr_->warn(" -- [SUPER] COMMITTED-PREFIX: refused to re-use occupied trajectory.");
                    } else if (taking_over_clear_brake) {
                        ros_ptr_->warn(" -- [SUPER] BRAKE-HANDOVER: detour became occupied before commit.");
                    } else {
                        ros_ptr_->warn(" -- [SUPER] TRAJ-PREFERENCE: candidate became occupied before commit.");
                    }
                    return false;
                }
            }
            return !candidate_needs_clearance_refresh || (ros_ptr_->getSimTime() < splice_wt &&
                                                          replan_total_t.stop() <= cfg_.replan_time_limit);
        };
        if (!cfg_.backup_traj_en) {
            if (!can_commit()) {
                return recover(FAILED);
            }
            cmd_traj_info_.setTrajectory(exp_traj_info);
            last_exp_traj_info_ = exp_traj_info;
            robot_on_backup_traj_ = false;
            gi_.new_goal = false;
            latest_replan.setRetCode(SUPER_SUCCESS_NO_BACKUP);
            log_commit("replan(no-backup)", -1);
            return SUCCESS;
        }
        BackupTraj back_traj_info;
        // 2）生成back轨迹
        TimeConsuming t_back("t_back", false);
        RET_CODE back_ret_code = generateBackupTrajectory(exp_traj_info, back_traj_info);
        time_consuming_[GENERATE_BACK_TRAJ] = t_back.stop();

        {
            ft += time_consuming_[EPX_TRAJ_FRONTEND] + time_consuming_[BACK_TRAJ_FRONTEND];
            ft_cnt++;
            bt += time_consuming_[BACK_TRAJ_OPT] + time_consuming_[EXP_TRAJ_OPT];
            bt_cnt++;
        }

        if (!can_commit()) {
            return recover(FAILED);
        }

        if (back_ret_code == SUCCESS) {
            cmd_traj_info_.setTrajectory(exp_traj_info, back_traj_info);
            last_exp_traj_info_ = exp_traj_info;
            robot_on_backup_traj_ = false;
            gi_.new_goal = false;
            log_commit("replan(backup)", static_cast<int>(back_ret_code));

            {
                // For visualization
                TimeConsuming t_viz("tviz", false);
                ros_ptr_->vizCommittedTraj(cmd_traj_info_.posTraj(), cmd_traj_info_.getBackupTrajStartTT());
                time_consuming_[VISUALIZATION] += t_viz.stop();
            }

            latest_replan.setRetCode(SUPER_SUCCESS_WITH_BACKUP);
            if (cfg_.print_log)
                ros_ptr_->info(" -- [SUPER] in [ReplanOnce]: Replan a new back traj success, all replan success.");
            return SUCCESS;
        } else if (back_ret_code == NO_NEED) {
            return recover(NO_NEED);
        } else if (back_ret_code == FINISH) {
            // Which means the exp traj is all in known free, no need for backup traj
            cmd_traj_info_.setTrajectory(exp_traj_info);
            last_exp_traj_info_ = exp_traj_info;
            robot_on_backup_traj_ = false;
            gi_.new_goal = false;
            log_commit("replan(free)", static_cast<int>(back_ret_code));

            {
                TimeConsuming t_viz("tviz", false);
                ros_ptr_->vizCommittedTraj(cmd_traj_info_.posTraj(), -1);
                time_consuming_[VISUALIZATION] += t_viz.stop();
            }

            if (cfg_.print_log)
                ros_ptr_->info(" -- [SUPER] in [ReplanOnce]: No need back traj success, all replan success.");
            latest_replan.setRetCode(SUPER_SUCCESS_NO_BACKUP);
            return SUCCESS;
        }
        ros_ptr_->warn(" -- [SUPER] in [ReplanOnce]: generateBackupTrajectory return {}, replan Failed return",
                       RET_CODE_STR[back_ret_code].c_str());
        return recover(FAILED);
    }

    void SuperPlanner::getOneHeartbeatTime(double &start_WT_pos, bool &traj_finish) {
        // 2026-11-28 review P0: this runs on the 100 Hz publish thread while the exec thread writes the
        // committed trajectory (setTrajectory); reading Trajectory::pieces unlocked is the same class of
        // race that crashed SITL twice before patch18.
        cmd_traj_info_.lock();
        double eval_t = (ros_ptr_->getSimTime() - cmd_traj_info_.getStartWallTime());
        traj_finish = false;
        double total_dur = cmd_traj_info_.getTotalDuration();
        if (eval_t > total_dur) {
            traj_finish = true;
            eval_t = total_dur;
        }
        start_WT_pos = cmd_traj_info_.getStartWallTime();
        if (cmd_traj_info_.backupTrajAvilibale() && eval_t > cmd_traj_info_.getBackupTrajStartTT()) {
            robot_on_backup_traj_ = true;
        } else {
            robot_on_backup_traj_ = false;
        }
        cmd_traj_info_.unlock();
    }

    Trajectory SuperPlanner::getCommittedPositionTrajectory() {
        return cmd_traj_info_.posTraj();
    }

    Trajectory SuperPlanner::getCommittedYawTrajectory() {
        return cmd_traj_info_.yawTraj();
    }


    void SuperPlanner::getOneCommandFromTraj(StatePVAJ &pvaj,
                                             double &yaw,
                                             double &yaw_dot,
                                             bool &on_backup_traj,
                                             bool &traj_finish) {
        cmd_traj_info_.lock();
        const double &cur_t = ros_ptr_->getSimTime();
        const double &cmd_start_WT = cmd_traj_info_.getStartWallTime();
//        const bool &backup_avilibale = cmd_traj_info_.backupTrajAvilibale();
//        const double &backup_start_TT = cmd_traj_info_.getBackupTrajStartTT();
        const double &total_dur = cmd_traj_info_.getTotalDuration();

        traj_finish = (cur_t - cmd_start_WT) > total_dur;
        const double eval_t = std::clamp(cur_t - cmd_start_WT, 0.0, total_dur);

//        bool last_round_robot_on_backup_traj = robot_on_backup_traj_;
        robot_on_backup_traj_ = cmd_traj_info_.isTTOnBackupTraj(eval_t);
        on_backup_traj = robot_on_backup_traj_;

        pvaj = cmd_traj_info_.posTraj().getState(eval_t);


        /// Get Yaw planning
        static double last_yaw = robot_state_.yaw;

        yaw = cmd_traj_info_.getYaw((eval_t))[0];
        yaw_dot = cmd_traj_info_.getYawRate((eval_t))[0];
        if (traj_finish) {
            pvaj.rightCols<3>().setZero();
            yaw_dot = 0.0;
        }

        if (isnan(yaw)) {
            yaw = last_yaw;
            yaw_dot = 0;
        } else {
            last_yaw = yaw;
        }
        if (isnan(yaw_dot)) {
            yaw_dot = 0;
        }

//        if (last_round_robot_on_backup_traj != robot_on_backup_traj_) {
//            if (last_round_robot_on_backup_traj) {
//                ros_ptr_->info(" -- [CMD] Emergency Stop End ========================");
//            } else {
//                ros_ptr_->info(" -- [CMD] Emergency Stop Start ========================");
//            }
//        }

//        double cur_yaw = geometry_utils::get_yaw_from_quaternion(robot_state_.q);
        cmd_traj_info_.unlock();
    }


    void SuperPlanner::getModuleTimeConsuming(vector<double> &time) {
        time = time_consuming_;
        std::fill(time_consuming_.begin(), time_consuming_.end(), 0);
    }


    RET_CODE SuperPlanner::generateExpTraj(ExpTraj &last_exp_traj_info, ExpTraj &out_exp_traj_info,
                                          bool repair_blocked_guide) {
        /* 1) Log the exp traj frontend time*/
        TimeConsuming t_exp_frontend("t_exp_frontend", false);

        // use hot init or not, just prepare a guide path, a guide t, init and fina state and sfc for exp traj opt
        StatePVAJ pos_init_state, pos_fina_state;
        double recovery_stop_time = -1.0;
        bool used_general_bc = false;   ///< WHTF-GENERAL-BC (patch 17) -- for the zero-start retry below
        PolytopeVec sfc;
        vec_Vec3f guide_path;
        bool astar_used = false;   ///< WHTF-REPLAN-DEBUG: did this replan run A*?
        // the guide_stamp saves a TT
        vector<double> guide_stamp;
        double guide_path_end_vel{0.0};
        int reserve_size = cfg_.planning_horizon / cfg_.resolution * 1.2;
        guide_path.reserve(reserve_size);
        guide_stamp.reserve(reserve_size);

        Vec4f init_yaw{robot_state_.yaw, 0, 0, 0};
        Vec4f fina_yaw{0, 0, 0, 0};


        // alias for last_exp_traj_info
        Trajectory guide_pos_traj, guide_yaw_traj, last_exp_traj;

        // record the wall time (WT) and the trajectory time (TT) at the start of the replan.
        const double replan_process_start_WT = ros_ptr_->getSimTime();
        double replan_process_start_TT, replan_state_TT;

        /* 2) Check last exp traj */
        if (last_exp_traj_info.empty()) {
            /* 2.1) Perform rest2rest exp traj generation */
            // just skip the first part of the guide trajectory
            pos_init_state.setZero();
            pos_init_state.col(0) = local_start_p_;
            /// HOT START (super_planner/hot_start_en).  A rest2rest plan is correct the first time a
            /// goal arrives; it is WRONG when it is re-issued because the committed trajectory ran
            /// out while the vehicle was still flying.  That is the normal case at a waypoint:
            /// fsm_ros2.hpp's getPoseFromTraj() sends the FSM to GENERATE_TRAJ on `traj_finish_`
            /// unless it is already within 0.1 m of the goal, so the next plan starts where the
            /// last one ended -- at speed -- and zeroing col(1) makes the reference brake to 0 and
            /// then accelerate again (measured: 29 full stops in 80 s, 20 % of the route below
            /// 0.5 m/s, missionA-pg-01).  Injecting the measured velocity keeps the handover
            /// continuous.  Everything else -- SFC, A*, MINCO, the terminal rest at the goal -- is
            /// untouched.
            if (start_from_held_command_) {
                init_yaw[0] = held_yaw_;
            } else if (cfg_.general_bc_en) {
                /// WHTF-GENERAL-BC (patch 17).  The vehicle is a CONTINUOUS system: at a handover it is
                /// moving (and accelerating) while the planner starts a fresh MINCO problem.  Hand the
                /// optimiser the measured state so the new trajectory starts on the same physical state
                /// -- no brake-to-zero, no reference cusp.  The caps are the planner's own envelope.
                Vec3f v0 = robot_state_.v;
                const double vn0 = v0.norm();
                const double v_cap = maxVelEff();
                if (vn0 > v_cap && vn0 > 1e-6) { v0 *= v_cap / vn0; }
                if (vn0 > 1e-3) { pos_init_state.col(1) = v0; }
                Vec3f a0 = robot_state_.a;
                const double an0 = a0.norm();
                const double a_cap = cfg_.exp_traj_cfg.max_acc;
                if (an0 > a_cap && an0 > 1e-6) { a0 *= a_cap / an0; }
                if (an0 > 1e-3) { pos_init_state.col(2) = a0; }
                used_general_bc = true;
                cout << " -- [SUPER] GENERAL-BC: start from measured state" << endl;
            } else if (cfg_.hot_start_en) {
                Vec3f v0 = robot_state_.v;
                const double vn0 = v0.norm();
                const double v_cap = maxVelEff() * cfg_.hot_start_vel_ratio;   // WHTF-HOTRATIO
                if (vn0 > v_cap && vn0 > 1e-6) {
                    v0 *= v_cap / vn0;
                }
                const double stop_dis = v_cap * v_cap / (2.0 * cfg_.exp_traj_cfg.max_acc) + 0.3;
                if (vn0 > 0.05 && (gi_.goal_p - local_start_p_).norm() > stop_dis) {
                    pos_init_state.col(1) = v0;
                }
            }
            replan_process_start_TT = -1;
            replan_state_TT = -1;
        } else {
            guide_pos_traj = cmd_traj_info_.posTraj(); // last_exp_traj;
            guide_yaw_traj = cmd_traj_info_.yawTraj(); //last_exp_traj_info.exp_yaw_traj;
            last_exp_traj = last_exp_traj_info.posTraj();

            replan_process_start_TT = replan_process_start_WT - guide_pos_traj.start_WT;
            replan_state_TT = replan_process_start_TT + cfg_.replan_forward_dt;
            /* 2.2) Perform collision check on last exp traj*/
            vector<TimePosPair> last_exp_traj_time_pos;
            vector<double> last_exp_traj_vel;


            // check early exit condition
            // 1) if the replan state is beyond the last cmd traj, return NO_NEED
            if (replan_state_TT >= cmd_traj_info_.getTotalDuration()) {
                out_exp_traj_info = last_exp_traj_info;

                if (robot_on_backup_traj_) {
                    if (cfg_.print_log)
                        ros_ptr_->warn(
                                " -- [SUPER] Replan, emergency stop, return FAILED and wait for plan form rest.");
                    return FAILED;
                }

                if (cfg_.print_log) {
                    ros_ptr_->warn(
                            " -- [generateExpTraj] replan_state_TT >= cmd_traj_info_.pos_traj.getTotalDuration(), return NONEED and wait for plan form rest.");
                }
                return NO_NEED;
            }

            if (!last_exp_traj_info.empty()) {
                const double last_exp_state_TT = replan_process_start_WT + cfg_.replan_forward_dt - last_exp_traj.start_WT;
                if (last_exp_state_TT >= last_exp_traj.getTotalDuration()) {
                    out_exp_traj_info = last_exp_traj_info;
                    if (cfg_.print_log)
                        ros_ptr_->warn(
                                " -- [generateExpTraj] replan_state_TT >= last_exp_traj.getTotalDuration(), return NONEED and wait for plan form rest.");
                    if (robot_on_backup_traj_) {
                        if (cfg_.print_log)
                            ros_ptr_->warn(
                                    " -- [SUPER] Replan, emergency stop, return FAILED and wait for plan form rest.");
                        return FAILED;
                    } else {
                        return NO_NEED;
                    }
                }

                /// 1) Check a series of early termination conditions.
                /// WHTF-NO-NEED-BLOCKED (2026-11-29): the early NO_NEED return keeps the OLD plan even when the
                /// map has GAINED a new obstacle.  This is exactly the grazing-pillar failure (§146): the trunk is
                /// occluded until ~2 s before the crossing, the single-corridor plan was never revised, and the
                /// aircraft flew through it.  Sample the remaining committed trajectory against the inflated map;
                /// if it is now blocked, FORCE a real re-plan instead of returning NO_NEED.
                // WHTF-NNB-GATE (2026-11-29): the NO_NEED-blocked check was added AFTER the 205a/b clean
                // baseline and its only A/B trigger count was 0-1/flight; every flight since the rebuild that
                // carries it has shown 3x worse cmd-vs-truth tracking (see docs §159).  Gate it so the old
                // behaviour (205a/b era) can be reproduced without rebuilding: WHTF_NO_NEED_BLOCKED=0.
                static const bool _nnb_en = []() {
                    const char *v = std::getenv("WHTF_NO_NEED_BLOCKED");
                    return !(v != nullptr && std::string(v) == "0");
                }();
                bool committed_now_blocked = repair_blocked_guide;
                if (_nnb_en && !gi_.new_goal && !cmd_traj_info_.empty() && !committed_now_blocked) {
                    const double _dur = cmd_traj_info_.getTotalDuration();
                    int _nblk = 0;
                    for (double _t = std::max(0.0, replan_process_start_TT); _t <= _dur + 1e-9;
                         _t += std::max(0.05, cfg_.resolution * 2.0)) {
                        // NOTE: use the NON-inflated occupancy here.  The optimiser only guarantees
                        // robot_r (0.1 m) while the inflated shell is 0.2 m, so the inflated check flagged
                        // almost every normal plan (MEASURED 330-409 false "blocked" events per sortie).
                        if (map_ptr_->isOccupied(cmd_traj_info_.getPos(_t))) { _nblk++; }
                    }
                    if (_nblk > 0) {
                        committed_now_blocked = true;
                        ros_ptr_->warn(" -- [SUPER] REPLAN-BLOCKED: {} sample(s) of the committed trajectory are "
                                       "now OCCUPIED in the map -> force re-plan (was NO_NEED)", _nblk);
                    }
                }
                if (!gi_.new_goal && last_exp_traj_info.getSFCSize() == 1 && last_exp_traj_info.connectedToGoal()
                        && !committed_now_blocked) {
                    if (cfg_.print_log) {
                        ros_ptr_->warn(
                                " -- [SUPER] Replan, last exp have only one corridor and connected to goal return NONEED.");
                    }

                    out_exp_traj_info = last_exp_traj_info;
                    if (robot_on_backup_traj_) {
                        if (cfg_.print_log)
                            ros_ptr_->warn(
                                    " -- [SUPER] Replan, emergency stop, return FAILED and wait for plan form rest.");
                        return FAILED;
                    } else {
                        return NO_NEED;
                    }
                }

                if (!gi_.new_goal && !committed_now_blocked &&
                    (gi_.goal_p - last_exp_traj.getPos(last_exp_state_TT)).norm() < cfg_.resolution * 3) {
                    // Return if the traj close to goal
                    out_exp_traj_info = last_exp_traj_info;
                    out_exp_traj_info.setGoalConnectedFlag(true);

                    ros_ptr_->warn(" -- [SUPER] Replan, close to goal and return NONEED.");
                    if (robot_on_backup_traj_) {
                        ros_ptr_->warn(
                                " -- [SUPER] Replan, emergency stop, return FAILED and wait for plan form rest.");
                        return FAILED;
                    } else {
                        return NO_NEED;
                    }
                }
            }
            /// Ready for replan.
            out_exp_traj_info.setGoalConnectedFlag(false);

            // * 2) Check if in backup trajectory. While in backup trajectory,
            // *    the guide trajectory should be a part of cmd trajectory.
            // TODO: Why cannot directly replan on cmd traj? 241121

            // * 3) Perform collision check on the guide trajectory.
            // TODO 0929 critical change for hot init.
            double eval_t = replan_state_TT; //replan_process_start_TT;
            double guide_end_t = guide_pos_traj.getTotalDuration();
            const double passage_t = last_exp_traj_info.getGoalPassageTime();
            if (hasCommittedGoalPassage()) {
                // A PVA passage can have a checked stop appended for contingencies.
                // Keep that stop in the committed command, out of the next A* guide.
                const double passage_on_command = last_exp_traj.start_WT + passage_t - guide_pos_traj.start_WT;
                guide_end_t = std::min(guide_end_t, passage_on_command);
            }

            Vec3f temp_pt, last_sample_pt;
            last_exp_traj_time_pos.clear();
            last_exp_traj_info.setWholeTrajKnownFreeFlag(true);
            last_sample_pt = guide_pos_traj.getPos(eval_t);
            eval_t += cfg_.sample_traj_dt;
            // * 4) 记录replan点在evaluated_pts上的id
            int replan_id = -1;
            for (; eval_t < guide_end_t; eval_t += cfg_.sample_traj_dt) {
                temp_pt = guide_pos_traj.getPos(eval_t);
                if ((temp_pt - last_sample_pt).norm() < cfg_.resolution * 0.8) {
                    continue;
                }

                rog_map::GridType temp_grid = map_ptr_->getInfGridType(temp_pt);

                if (temp_grid == rog_map::GridType::OCCUPIED || temp_grid == rog_map::GridType::OUT_OF_MAP) {
                    last_exp_traj_info.setWholeTrajKnownFreeFlag(false);
                    break;
                }
                if (eval_t > replan_state_TT && replan_id == -1) {
                    replan_id = last_exp_traj_time_pos.size();
                }
                last_exp_traj_time_pos.emplace_back(eval_t, temp_pt);
                last_exp_traj_vel.emplace_back(guide_pos_traj.getVel(eval_t).norm());
                last_sample_pt = temp_pt;
            }


            // * 6) Decide where to split the original exp trajecory and re-plan a new one with an A*,
            // *    If the whole trajectory if free,  the whole trajectory should be receding and if not, or a new goal
            // *    is given, we should only receiding a small distance and replan new trajectory ASAP
            double split_dis = cfg_.receding_dis;
            /// WHTF-KEEP-OLD-GOAL (patch 22, plan A, 2026-11-27). Retain the clear approach
            /// to the previous corner when the splice has yet to reach it.
            if (cfg_.receding_dis > 0.0) {
                if (!gi_.new_goal) {
                    // Reuse the whole free guide for a settled goal. A rolling endpoint
                    // gets a bounded prefix so previous local deviations do not accumulate.
                    if (last_exp_traj_info.wholeTrajKnownFree() && last_exp_traj_info.connectedToGoal()) {
                        split_dis = std::numeric_limits<double>::max();
                    }
                } else {
                    // Reuse the clear samples collected above, including when a blockage
                    // truncated the sampling. Reserve 4 m of horizon for the new search.
                    split_dis = std::max(cfg_.receding_dis, cfg_.planning_horizon - 4.0);
                }
            }
            if (std::getenv("WHTF_REPLAN_DEBUG") != nullptr) {
                std::ostringstream ros_;
                ros_.setf(std::ios::fixed); ros_.precision(3);
                ros_ << "REPLANDBG wall=" << ros_ptr_->getSimTime()
                     << " new_goal=" << (gi_.new_goal ? 1 : 0)
                     << " keep=" << (cfg_.keep_old_goal_guide ? 1 : 0)
                     << " whole_free=" << (last_exp_traj_info.wholeTrajKnownFree() ? 1 : 0)
                     << " split=" << (split_dis > 1e5 ? -1.0 : split_dis)
                     << " remain=" << (cmd_traj_info_.getTotalDuration() - replan_state_TT);
                std::cout << ros_.str() << std::endl;
            }


            // * 7）Begin replan process, first get the replan state from the committed trajectory.
            if (!guide_pos_traj.getState(replan_state_TT, pos_init_state)) {
                ros_ptr_->warn(" -- [SUPER] Invalid traj or eval t");
                return FAILED;
            }
            /// WHTF-REPLAN-START (2026-11-28): measure the difference between the user-proposed
            /// "start the next segment from the PREVIOUS PLAN's progress point" (this branch) and the
            /// measured state (what PlanFromRest/hot_start uses).
            if (gi_.new_goal) {
                std::cout << " -- [SUPER] REPLAN-START new_goal: ref_progress(t=" << replan_state_TT
                          << ") p=(" << pos_init_state.col(0).transpose() << ") v=("
                          << pos_init_state.col(1).transpose() << ") | measured p=("
                          << robot_state_.p.transpose() << ") v=(" << robot_state_.v.transpose()
                          << ") | dp=" << (pos_init_state.col(0) - robot_state_.p).norm()
                          << " dv=" << (pos_init_state.col(1) - robot_state_.v).norm() << std::endl;
            }
            // * Generate guide path with time stampe, for hot trajectory initialization
            // * the guide stamp is time from the replan start t
            guide_stamp.clear();
            guide_path.clear();
            if (repair_blocked_guide || split_dis <= 0 || last_exp_traj_time_pos.empty()) {
                /// No need receding, just path search.
                guide_path.push_back(pos_init_state.col(0));
                guide_stamp.push_back(0.0);
                last_exp_traj_time_pos.clear();
                last_exp_traj_time_pos.emplace_back(replan_state_TT, pos_init_state.col(0));
                guide_path_end_vel = robot_state_.v.norm();
            } else {
                temp_pt = last_exp_traj_time_pos.back().second;
                // * 8) Pop all evaluated pts after the sampled point.
                while (map_ptr_->isOccupiedInflate(temp_pt) ||
                       (temp_pt - pos_init_state.col(0)).norm() > split_dis) {
                    last_exp_traj_time_pos.pop_back();
                    last_exp_traj_vel.pop_back();
                    if (last_exp_traj_time_pos.empty()) {
                        ros_ptr_->warn(" -- [SUPER] WARN, all traj is collide in INF2");
                        break;
                    }
                    temp_pt = last_exp_traj_time_pos.back().second;
                }
                if (!last_exp_traj_time_pos.empty()) {
                    for (long unsigned int i = 0; i < last_exp_traj_time_pos.size(); i++) {
                        guide_path.push_back(last_exp_traj_time_pos[i].second);
                        guide_stamp.push_back(last_exp_traj_time_pos[i].first - last_exp_traj_time_pos.front().first);
                        guide_path_end_vel = last_exp_traj_vel[i];
                    }
                } else {
                    guide_path.push_back(pos_init_state.col(0));
                    guide_stamp.push_back(0.0);
                    last_exp_traj_time_pos.emplace_back(replan_state_TT, pos_init_state.col(0));
                    guide_path_end_vel = robot_state_.v.norm();
                }
            }
        }

        // second, geometry part of the guide path
        ///=================The Second Part of Guide Path ================================================

        if (cfg_.fixed_goal_altitude) {
            pos_init_state.row(2).setZero();
            pos_init_state(2, 0) = gi_.goal_p.z();
        }
        if (guide_path.empty() ||
            ((guide_path.front() - pos_init_state.col(0)).norm() > 1e-2)) {
            guide_path.insert(guide_path.begin(), pos_init_state.col(0));
            guide_stamp.insert(guide_stamp.begin(), 0.0);
        }

        double guide_path_length = geometry_utils::computePathLength(guide_path);
        double temp_horizon = cfg_.planning_horizon - guide_path_length;

        auto append_astar = [&](const Vec3f &target, double horizon) -> bool {
            if (horizon <= cfg_.resolution * 2) {
                return true;
            }
            if ((guide_path.back() - target).norm() < cfg_.resolution * 5 &&
                map_ptr_->insideLocalMap(target) && map_ptr_->getInfGridType(target) != GridType::OCCUPIED &&
                map_ptr_->isLineFree(guide_path.back(), target, true, cfg_.frontend_in_known_free) &&
                (!cfg_.fixed_goal_altitude || cfg_.traj_clearance_check_mode < 2 ||
                 astar_ptr_->isBodyLineFree(guide_path.back(), target))) {
                guide_stamp.push_back(guide_stamp.back() +
                                      (guide_path.back() - target).norm() / maxVelEff());
                guide_path.push_back(target);
                return true;
            }
            vec_Vec3f new_path;
            astar_used = true;
            if (!PathSearch(guide_path.back(), target, horizon, new_path)) {
                ros_ptr_->warn(" -- [SUPER] PathSearch for new path failed");
                return false;
            }
            if (new_path.size() < 2) {
                ros_ptr_->warn(" -- [SUPER] PathSearch for new path failed");
                return false;
            }
            double total_dis{0.0};
            vector<double> dis(new_path.size());
            Vec3f last_p = new_path.back();
            for (int i = static_cast<int>(new_path.size()) - 2; i >= 0; i--) {
                total_dis += (new_path[i] - last_p).norm();
                dis[i + 1] = total_dis;
                last_p = new_path[i];
            }
            total_dis += (new_path.front() - guide_path.back()).norm();
            dis[0] = total_dis;
            vector<double> stamps(new_path.size(), 0), dt(new_path.size(), 0);
            double last_stamp = 0;
            for (int i = static_cast<int>(dis.size()) - 1; i >= 0; i--) {
                double vel;
                geometry_utils::simplePMTimeAllocator(cfg_.exp_traj_cfg.max_acc, maxVelEff(),
                                                      guide_path_end_vel, total_dis, dis[i], stamps[i], vel);
                dt[i] = stamps[i] - last_stamp;
                last_stamp = stamps[i];
            }
            double time_stamp = guide_stamp.back();
            for (long unsigned int i = 1; i < new_path.size(); i++) {
                time_stamp += dt[i];
                guide_path.emplace_back(new_path[i]);
                guide_stamp.emplace_back(time_stamp);
            }
            // the next segment starts with the velocity at the end of this one (approx: max_vel)
            guide_path_end_vel = std::min(maxVelEff(), std::max(0.3, guide_path_end_vel));
            return true;
        };

        if (temp_horizon > cfg_.resolution * 2) {
            bool guide_reaches_via = !gi_.has_via;
            if (gi_.has_via) {
                const double via_tolerance = 3.0 * cfg_.resolution;
                for (const auto &point : guide_path) {
                    if ((point - gi_.via_p).norm() <= via_tolerance) {
                        guide_reaches_via = true;
                        break;
                    }
                }
                if (!guide_reaches_via) {
                    if (!append_astar(gi_.via_p, temp_horizon)) {
                        return FAILED;
                    }
                    guide_reaches_via = (guide_path.back() - gi_.via_p).norm() <= via_tolerance;
                    guide_path_length = geometry_utils::computePathLength(guide_path);
                    temp_horizon = cfg_.planning_horizon - guide_path_length;
                }
            }
            // A horizon-limited path toward the via is useful on its own. Only
            // search for the following goal after the guide reaches the via.
            if (guide_reaches_via && !append_astar(gi_.goal_p, temp_horizon)) {
                return FAILED;
            }
        }
        // sanitize: the corridor generator throws on degenerate polylines (duplicate consecutive points,
        // zero-length segments).  A via segment can create such a point; drop them before the SFC stage.
        {
            vec_Vec3f sanitized;
            vector<double> sanitized_stamp;
            for (size_t i = 0; i < guide_path.size(); ++i) {
                if (!sanitized.empty() && (guide_path[i] - sanitized.back()).norm() < 1e-3) {
                    continue;
                }
                sanitized.push_back(guide_path[i]);
                sanitized_stamp.push_back(i < guide_stamp.size() ? guide_stamp[i] : 0.0);
            }
            guide_path = sanitized;
            guide_stamp = sanitized_stamp;
        }

        /// WHTF-GUIDE-CACHE (Phase 1 round 14, 2026-11-27): Nav2 CheckIfNewPathNeeded-style path reuse.
        /// MEASURED (guide_flip.py, 129a/130a/131a): the guide polyline changes at 7.3-7.5 Hz with a base
        /// jump p90 of 0.36-0.40 m and 105-116 jumps >0.35 m per sortie - the A* tail is re-chosen every
        /// replan.  If the goal has not moved, the cached guide is still collision-free on the SAME
        /// inflated map and it is younger than guide_cache_max_age, reuse it (cropped from the current
        /// position); only fall back to a fresh A* when one of those fails.
        if (cfg_.guide_cache_en && !gi_.has_via && guide_path.size() >= 3) {
            static vec_Vec3f cache_guide;
            static Vec3f cache_goal(9999, 9999, 9999);
            static double cache_wall = -1e9;
            const double now_wall = ros_ptr_->getSimTime();
            bool reused = false;
            if (!cache_guide.empty() && (gi_.goal_p - cache_goal).norm() < 0.3 &&
                (now_wall - cache_wall) <= cfg_.guide_cache_max_age) {
                bool free_ok = true;
                for (size_t j = 0; j < cache_guide.size() && free_ok; ++j) {
                    if (map_ptr_->isOccupiedInflate(cache_guide[j])) { free_ok = false; }
                    if (j + 1 < cache_guide.size()) {
                        const Vec3f m = (cache_guide[j] + cache_guide[j + 1]) * 0.5f;
                        if (map_ptr_->isOccupiedInflate(m)) { free_ok = false; }
                    }
                }
                if (free_ok) {
                    const Vec3f start = guide_path.front();
                    double dbest = 1e9;
                    size_t jbest = 0;
                    for (size_t j = 0; j < cache_guide.size(); ++j) {
                        const double dd = (cache_guide[j] - start).norm();
                        if (dd < dbest) { dbest = dd; jbest = j; }
                    }
                    if (dbest < 0.8) {
                        vec_Vec3f g2;
                        g2.reserve(cache_guide.size() - jbest + 2);
                        g2.push_back(start);
                        for (size_t j = jbest; j < cache_guide.size(); ++j) { g2.push_back(cache_guide[j]); }
                        if ((g2.back() - gi_.goal_p).norm() > 0.05) { g2.push_back(gi_.goal_p); }
                        guide_path = g2;
                        guide_stamp.clear();
                        double tt = 0.0;
                        const double vr = std::max(maxVelEff(), 1e-3);
                        for (size_t i = 0; i < guide_path.size(); ++i) {
                            if (i > 0) { tt += (guide_path[i] - guide_path[i - 1]).norm() / vr; }
                            guide_stamp.emplace_back(tt);
                        }
                        reused = true;
                        std::cout << " -- [SUPER] GUIDE-CACHE: reused " << guide_path.size()
                                  << " pts (age " << (now_wall - cache_wall) << " s)" << std::endl;
                    }
                }
            }
            if (!reused) {
                cache_guide = guide_path;
                cache_goal = gi_.goal_p;
                cache_wall = now_wall;
            }
        }
        guide_path_length = geometry_utils::computePathLength(guide_path);

        bool connected_goal = (guide_path.back() - gi_.goal_p).norm() < cfg_.resolution * 2;
        out_exp_traj_info.setGoalConnectedFlag(connected_goal);

        /// WHTF-PVA-TAIL (patch 15, 2026-11-26).  A PVA goal carries a terminal velocity, but SUPER's
        /// trajectory endpoint is `guide_path.back()`, which is the goal itself -- so MINCO has to finish
        /// AT the corner and the reference collapses there (MEASURED phase9f: command 0.07-0.29 m/s at
        /// every corner, ~3 s dwell, 0.2-0.76 m back-and-forth).  Append a short straight tail along the
        /// terminal velocity and re-point the terminal position at the tail end: the corner remains a
        /// guide/corridor interior point (so the waypoint is still passed), the endpoint moves past it.
        if (!cfg_.stop_at_trajectory_end && connected_goal && cfg_.goal_pva_en &&
            cfg_.pva_tail_len > 0.0 && !guide_path.empty()) {
            Vec3f gv(gi_.goal_v[0], gi_.goal_v[1], 0.0);
            const double gvn = gv.norm();
            if (gvn > 0.10) {
                const Vec3f tail_start = guide_path.back();
                const double stamp0 = guide_stamp.empty() ? 0.0 : guide_stamp.back();
                const double v_ref = std::max(maxVelEff(), 1e-3);
                Vec3f u = gv / gvn;
                Vec3f u_in(1.0, 0.0, 0.0);
                if (guide_path.size() >= 2) {
                    const Vec3f a = guide_path[guide_path.size() - 2];
                    Vec3f d = tail_start - a;
                    d.z() = 0.0;
                    const double dn = d.norm();
                    if (dn > 1e-6) { u_in = d / dn; }
                }
                double tail_len = cfg_.pva_tail_len;
                if (cfg_.pva_tail_adaptive) {
                    /// WHTF-ADAPTIVE-TAIL (patch 20, 2026-11-27).  The outgoing direction is not always the
                    /// free direction in this forest (c2 has a pillar 1.0 m past the corner).  Sample 9
                    /// directions in +-60 deg, march the inflated map in 5 cm steps, pick the longest
                    /// KNOWN_FREE run with a small penalty for deviating from goal_v.  The corner remains
                    /// the A* endpoint / guide interior point; only the run-out after it moves.
                    double best_score = -1e9, best_free = 0.0;
                    Vec3f best_dir = u;
                    for (int k = -4; k <= 4; ++k) {
                        const double th = static_cast<double>(k) * M_PI / 12.0;   // +-60 deg, 15 deg steps
                        Vec3f cd(std::cos(th) * u.x() - std::sin(th) * u.y(),
                                 std::sin(th) * u.x() + std::cos(th) * u.y(), 0.0);
                        double fre = 0.0;
                        for (double dd = 0.15; dd <= cfg_.pva_tail_len + 1e-9; dd += 0.05) {
                            const Vec3f p = tail_start + cd * dd;
                            if (map_ptr_->getInfGridType(p) != rog_map::GridType::KNOWN_FREE) { break; }
                            fre = dd;
                        }
                        const double score = fre - 0.02 * std::abs(static_cast<double>(k));
                        if (score > best_score) { best_score = score; best_dir = cd; best_free = fre; }
                    }
                    if (best_free >= 0.35) {
                        tail_len = std::min(cfg_.pva_tail_len, best_free - 0.05);
                        u = best_dir;
                        gi_.goal_v[0] = static_cast<float>(u.x() * gvn);
                        gi_.goal_v[1] = static_cast<float>(u.y() * gvn);
                        gi_.goal_v[2] = 0.0f;
                        if (cfg_.print_log) {
                            cout << " -- [SUPER] ADAPTIVE-TAIL: free run " << best_free
                                 << " m, tail " << tail_len << " m, dir (" << u.x() << "," << u.y()
                                 << ")" << endl;
                        }
                    } else {
                        tail_len = 0.0;
                    }
                }
                if (tail_len > 0.05) {
                    Vec3f u_mid = u_in + u;
                    u_mid.z() = 0.0;
                    const double unm = u_mid.norm();
                    if (unm > 1e-6) { u_mid = u_mid / unm; } else { u_mid = u; }
                    const double d1 = 0.35 * tail_len;
                    const double a2 = 0.70 * tail_len;
                    const double d3 = tail_len;
                    guide_path.emplace_back(tail_start + u_mid * d1);
                    guide_stamp.emplace_back(stamp0 + d1 / v_ref);
                    guide_path.emplace_back(tail_start + u * a2);
                    guide_stamp.emplace_back(stamp0 + a2 / v_ref);
                    guide_path.emplace_back(tail_start + u * d3);
                    guide_stamp.emplace_back(stamp0 + d3 / v_ref);
                    if (cfg_.print_log) {
                        ros_ptr_->info(" -- [SUPER] PVA-TAIL: appended " + std::to_string(tail_len)
                                       + " m run-out past the goal");
                    }
                }
            }
        }

        /// WHTF-GUIDE-DEBUG (Phase 1 round 13, 2026-11-27): print the finished guide polyline when it
        /// changes enough, so the offline loop analysis can see whether the A* guide flips sides around
        /// a pillar cluster at the edge midpoints (the remaining S2 loops in 120a/121a/122a).
        if (std::getenv("WHTF_GUIDE_DEBUG") != nullptr && !guide_path.empty()) {
            static Vec3f last_front(9999, 9999, 9999);
            static double last_wall = -1e9;
            static size_t last_n = 0;
            double dev = 999.0;
            if (last_n == guide_path.size() && last_n > 0) {
                dev = 0.0;
                for (size_t i = 0; i < guide_path.size(); ++i) {
                    // store last guide in a function-static vector
                    static vec_Vec3f last_guide;
                    (void)last_guide;
                    break;
                }
                dev = (guide_path.front() - last_front).norm();
            }
            const double wall = ros_ptr_->getSimTime();
            if (wall - last_wall > 0.5 || dev > 0.5) {
                last_wall = wall;
                last_front = guide_path.front();
                last_n = guide_path.size();
                std::ostringstream os;
                os.setf(std::ios::fixed); os.precision(2);
                os << "GUIDEDBG wall=" << wall << " n=" << guide_path.size()
                   << " goal=(" << gi_.goal_p.x() << "," << gi_.goal_p.y() << ")"
                   << " len=" << guide_path_length << " astar=" << (astar_used ? 1 : 0) << " pts=";
                const size_t stride = std::max<size_t>(1, guide_path.size() / 40);
                for (size_t i = 0; i < guide_path.size(); i += stride) {
                    os << "(" << guide_path[i].x() << "," << guide_path[i].y() << ")";
                }
                os << " END=(" << guide_path.back().x() << "," << guide_path.back().y() << ")";
                std::cout << os.str() << std::endl;
            }
        }

        sfc.clear();
        {
            TimeConsuming t_viz("tviz", false);
            ros_ptr_->vizFrontendPath(guide_path);
            time_consuming_[VISUALIZATION] += t_viz.stop();
        }
        shifted_sfc_start_pt_ = Vec3f(9999,9999,9999);
        // An angled through-waypoint needs a separate terminal segment so the
        // requested exit tangent does not bend the whole preceding straight.
        const Vec3f guide_span = guide_path.back() - guide_path.front();
        const bool allow_straight_corridor = !connected_goal || !cfg_.goal_pva_en ||
            guide_span.cross(gi_.goal_v).norm() <= 0.15 * guide_span.norm() * gi_.goal_v.norm();
        bool bool_ret_code = false;
        try {
            size_t last_covered = 0;
            bool_ret_code = cg_ptr_->SearchPolytopeOnPath(guide_path, sfc, shifted_sfc_start_pt_,
                                                          cfg_.use_fov_cut, allow_straight_corridor, &last_covered,
                                                          cfg_.fixed_goal_altitude);
            if (!bool_ret_code && cfg_.fixed_goal_altitude && cfg_.stop_at_trajectory_end) {
                size_t prefix_end = last_covered;
                if (prefix_end > 0 && (guide_path[prefix_end] - guide_path.front()).norm() >= 0.4) {
                    // A later corridor can fail while an earlier section still has room to stop.
                    const vec_Vec3f prefix(guide_path.begin(), guide_path.begin() + prefix_end + 1);
                    bool_ret_code = cg_ptr_->SearchPolytopeOnPath(prefix, sfc, shifted_sfc_start_pt_,
                                                                  cfg_.use_fov_cut, true, nullptr, true);
                }
                if (!bool_ret_code && cfg_.traj_clearance_check_mode >= 2 &&
                    start_from_held_command_ && last_exp_traj_info.empty() &&
                    pos_init_state.middleCols<2>(1).norm() < 1e-5 &&
                    (pos_init_state.col(0) - guide_path.front()).norm() < 1e-5 &&
                    ros_ptr_->getSimTime() - replan_process_start_WT < cfg_.replan_time_limit) {
                    // An overlap can fail even at the first bend. Seed CIRI once
                    // along the clear departure chord, without a corridor join.
                    const Vec3f &start = guide_path.front();
                    prefix_end = 0;
                    for (size_t i = 1; i + 1 < guide_path.size(); ++i) {
                        const double distance = (guide_path[i] - start).norm();
                        if (distance > cfg_.corridor_line_max_length || !astar_ptr_->isBodyLineFree(start, guide_path[i])) {
                            break;
                        }
                        if (distance >= 2.0 * cfg_.resolution) {
                            prefix_end = i;
                        }
                    }
                    if (prefix_end > 0) {
                        Line departure{start, guide_path[prefix_end]};
                        Polytope corridor;
                        bool_ret_code = cg_ptr_->GeneratePolytopeFromLine(departure, corridor) &&
                            corridor.PointIsInside(departure.first, 0.0) && corridor.PointIsInside(departure.second, 0.0);
                        if (bool_ret_code) {
                            sfc = {std::move(corridor)};
                            shifted_sfc_start_pt_ = Vec3f(9999, 9999, 9999);
                            guide_path[1] = departure.second;
                            guide_stamp[1] = guide_stamp[prefix_end];
                            prefix_end = 1;
                        }
                    }
                }
                if (bool_ret_code) {
                    guide_path.resize(prefix_end + 1);
                    guide_stamp.resize(guide_path.size());
                    guide_path_length = geometry_utils::computePathLength(guide_path);
                    connected_goal = false;
                    recovery_stop_time = 0.0;
                    out_exp_traj_info.setGoalConnectedFlag(false);
                    ros_ptr_->info(" -- [SUPER] SFC-PREFIX: building a stop within {:.2f} m of feasible corridor.",
                                   guide_path_length);
                }
            }
        } catch (const std::exception &e) {
            // 2026-11-28: a malformed guide (e.g. a via segment doubling back) threw out of the corridor
            // generator and KILLED fsm_node mid-flight, which the supervisor reported as "plan box silent".
            // A planning failure must be a RET_CODE, never a crash.
            ros_ptr_->warn(" -- [SUPER] corridor generation threw [{}] -- plan rejected", e.what());
            return FAILED;
        }

        if (!bool_ret_code && cfg_.frontend_in_known_free) {
            // WHTF-UNKNOWN-FALLBACK: retry the corridor once with unknown-as-free (fresh take-off / map edges).
            cg_ptr_->SetUnknownAsOcc(false);
            try {
                bool_ret_code = cg_ptr_->SearchPolytopeOnPath(guide_path, sfc, shifted_sfc_start_pt_,
                                                              cfg_.use_fov_cut, allow_straight_corridor, nullptr,
                                                              cfg_.fixed_goal_altitude);
            } catch (const std::exception &e) {
                bool_ret_code = false;
            }
            if (bool_ret_code) {
                ros_ptr_->warn(" -- [SUPER] corridor conservative search failed -> fallback UNKNOWN_AS_FREE.");
            }
        }
        if (!bool_ret_code) {
            ros_ptr_->warn(" -- [SUPER] SearchPolytopeOnPath for new path failed");
            return FAILED;
        }
        {
            TimeConsuming t_viz("tviz", false);
            ros_ptr_->vizExpSfc(sfc);
            time_consuming_[VISUALIZATION] += t_viz.stop();
        }

        time_consuming_[EPX_TRAJ_FRONTEND] = t_exp_frontend.stop();


        pos_fina_state.setZero();
        pos_fina_state.col(0) = guide_path.back();
        const bool use_goal_pva = cfg_.goal_pva_en && connected_goal;
        const bool pass_through = connected_goal && requiresGoalPassage(gi_.goal_v, gi_.goal_a);
        if (pass_through && cfg_.fixed_goal_altitude &&
            (std::abs(gi_.goal_v.z()) > 1e-6 || std::abs(gi_.goal_a.z()) > 1e-6)) {
            out_exp_traj_info.setGoalConnectedFlag(false);
            ros_ptr_->warn(" -- [SUPER] GOAL-PVA: requested vertical motion needs a 3-D trajectory; goal still pending.");
            return FAILED;
        }
        if (use_goal_pva) {
            /// PVA GOAL (patch_goal_pva.py).  The terminal velocity comes from the GOAL, so a
            /// waypoint can be crossed without a stop while still being the goal of the
            /// trajectory.  Without this the corner is a rest point by construction.
            /// 2026-11-28 review P1-4: only apply it when the guide ACTUALLY connects to the goal;
            /// otherwise the optimiser is asked to hit the goal's exit velocity at a mid-leg point
            /// (REACH_HORIZON), which pulls the trajectory shape and can make it infeasible.
            pos_fina_state.col(1) = gi_.goal_v;
            pos_fina_state.col(2) = gi_.goal_a;
        } else if (!cfg_.stop_at_trajectory_end && !connected_goal && cfg_.goal_vel_en && guide_path_length > 2.0) {
            // A local planning endpoint can carry speed along its own guide.
            // The mission's exit velocity belongs to the actual mission goal.
            const Vec3f &end = guide_path.back();
            for (auto it = guide_path.rbegin() + 1; it != guide_path.rend(); ++it) {
                const Vec3f tangent = end - *it;
                if (tangent.norm() >= 0.4) {
                    pos_fina_state.col(1) = tangent.normalized() * maxVelEff() * 0.5;
                    break;
                }
            }
        }
        if ((connected_goal || recovery_stop_time < 0.0) &&
            (pos_fina_state.col(0) - gi_.goal_p).norm() < cfg_.resolution * 2) {
            if (!cfg_.goal_pva_en) { pos_fina_state.col(1).setZero(); }
            pos_fina_state.col(0) = gi_.goal_p;
        }
        if (cfg_.fixed_goal_altitude) {
            pos_fina_state.row(2).setZero();
            pos_fina_state(2, 0) = gi_.goal_p.z();
        }

        // Check observation within cruising stopping distance, including the time
        // allowed for map refresh and trajectory splicing. Sample by arc length so
        // distant unknown space and A* vertex spacing do not set the speed here.
        double plan_max_vel = maxVelEff();
        if (cfg_.perception_slow_vel > 0.0 && guide_path.size() > 1) {
            const double stopping_distance = plan_max_vel *
                (2.0 * cfg_.replan_forward_dt + 0.5 * minimumBrakeTime(cfg_, plan_max_vel));
            const double step = 2.0 * cfg_.resolution;
            double sample_distance = std::max(step, map_ptr_->getMapConfig().raycast_range_min);
            double distance = 0.0;
            int unknown = 0;
            int samples = 0;
            bool narrow_passage = false;
            const double lateral_reserve = 0.5 * map_ptr_->getMapConfig().inflation_resolution;
            for (size_t i = 1; i < guide_path.size() && sample_distance <= stopping_distance; ++i) {
                const Vec3f segment = guide_path[i] - guide_path[i - 1];
                const double length = segment.norm();
                if (length <= 1e-6) {
                    continue;
                }
                Vec3f lateral(-segment.y(), segment.x(), 0.0);
                const double horizontal_length = lateral.norm();
                if (horizontal_length > 1e-6) {
                    lateral *= lateral_reserve / horizontal_length;
                }
                const double end = std::min(distance + length, stopping_distance);
                for (; sample_distance <= end; sample_distance += step) {
                    const Vec3f point = guide_path[i - 1] + segment * ((sample_distance - distance) / length);
                    const auto cell = map_ptr_->getGridType(point);
                    ++samples;
                    if (cell == GridType::UNKNOWN || cell == GridType::FRONTIER || cell == GridType::OUT_OF_MAP) {
                        ++unknown;
                    }
                    if (!narrow_passage && horizontal_length > 1e-6) {
                        // Leave room for tracking near the coarse search shell.
                        // This affects velocity only, so A* can still use the passage.
                        const Vec3f left = point + lateral;
                        const Vec3f right = point - lateral;
                        narrow_passage = map_ptr_->isOccupiedInflate(left) || map_ptr_->isOccupiedInflate(right);
                    }
                }
                distance += length;
            }
            if (narrow_passage || (samples > 0 && static_cast<double>(unknown) / samples > cfg_.perception_unknown_ratio)) {
                plan_max_vel = std::min(plan_max_vel, cfg_.perception_slow_vel);
                std::cout << " -- [SUPER] PERCEPTION-SLOW: " << unknown << "/" << samples
                          << " unobserved samples within " << stopping_distance << " m, narrow=" << narrow_passage
                          << " -> max_vel " << plan_max_vel
                          << " (normal " << maxVelEff() << ")" << std::endl;
                const double terminal_speed = pos_fina_state.col(1).norm();
                if (!pass_through && terminal_speed > plan_max_vel && terminal_speed > 1e-6) {
                    pos_fina_state.col(1) *= plan_max_vel / terminal_speed;
                }
            }
        }
        if (pass_through && (pos_fina_state.col(1).norm() > plan_max_vel + 1e-6 ||
                             pos_fina_state.col(2).norm() > cfg_.exp_traj_cfg.max_acc + 1e-6)) {
            out_exp_traj_info.setGoalConnectedFlag(false);
            ros_ptr_->warn(" -- [SUPER] GOAL-PVA: requested motion exceeds the current limits "
                           "(v {:.2f}/{:.2f} m/s, a {:.2f}/{:.2f} m/s²); goal still pending.",
                           pos_fina_state.col(1).norm(), plan_max_vel, pos_fina_state.col(2).norm(),
                           cfg_.exp_traj_cfg.max_acc);
            return FAILED;
        }
        exp_traj_opt_->SetMaxVel(plan_max_vel);
        /// the guide time stamps were allocated with the configured max_vel; keep them as the initial guess (the
        /// optimiser enforces the per-plan bound itself).


        // optimize and update exp traj
        bool temp_ret;
        Trajectory out_traj;
        TimeConsuming t_exp_opt("t_exp_opt", false);
        auto original_sfc = sfc;
        temp_ret = exp_traj_opt_->optimize(pos_init_state,
                                           pos_fina_state,
                                           guide_path,
                                           guide_stamp,
                                           sfc,
                                           out_traj);
        if (!temp_ret && used_general_bc) {
            /// WHTF-GENERAL-BC RETRY (patch 17): a goal the current momentum cannot reach must not put
            /// the FSM into a failing loop -- retry ONCE from the historical zero-velocity start.
            ros_ptr_->warn(" -- [SUPER] GENERAL-BC: optimiser rejected the measured start state, "
                           "retrying from rest");
            pos_init_state.col(1).setZero();
            pos_init_state.col(2).setZero();
            sfc = original_sfc;
            temp_ret = exp_traj_opt_->optimize(pos_init_state,
                                               pos_fina_state,
                                               guide_path,
                                               guide_stamp,
                                               sfc,
                                               out_traj);
            used_general_bc = false;
        }
        time_consuming_[EXP_TRAJ_OPT] = t_exp_opt.stop();
        const auto record_exp_condition = [&]() {
            VecDf init_ts;
            vec_Vec3f init_ps;
            exp_traj_opt_->getInitValue(init_ts, init_ps);
            latest_replan.setExpCondition(init_ts, init_ps, pos_init_state, pos_fina_state, sfc);
        };
        record_exp_condition();

        double waypoint_time = -1.0;
        bool recovery_prefix_selected = false;
        const auto recovery_out_of_time = [&]() {
            return ros_ptr_->getSimTime() - replan_process_start_WT >= cfg_.replan_time_limit;
        };
        const auto try_recovery_prefix = [&](const char *reason) {
            if (recovery_prefix_selected || cfg_.traj_clearance_check_mode < 2 ||
                !cfg_.fixed_goal_altitude || !cfg_.stop_at_trajectory_end ||
                !start_from_held_command_ || !last_exp_traj_info.empty() || original_sfc.empty() ||
                guide_path.size() < 2 || recovery_out_of_time()) {
                return false;
            }
            const auto &held_traj = cmd_traj_info_.posTraj();
            StatePVAJ held_state;
            if (!held_traj.getState(held_traj.getTotalDuration(), held_state) ||
                !held_state.allFinite() ||
                (held_state.leftCols<3>() - pos_init_state.leftCols<3>()).cwiseAbs().maxCoeff() > 1e-5) {
                return false;
            }
            const Vec3f start = pos_init_state.col(0);
            const auto &first_corridor = original_sfc.front();
            if (!first_corridor.PointIsInside(start, 0.0)) {
                return false;
            }

            // Advance in guide order. The detour may initially lead away from the goal,
            // but it must not simply undo the preceding short recovery on this leg.
            const double min_progress = 2.0 * cfg_.resolution;
            Vec3f previous_start = start;
            const auto &previous = last_exp_traj_info.posTraj();
            if (!gi_.new_goal && last_exp_traj_info.getRecoveryStopTime() == 0.0 &&
                last_exp_traj_info.getSFCSize() == 1 && !previous.empty() &&
                previous.getVel(0.0).norm() <= 1e-5 && previous.getAcc(0.0).norm() <= 1e-5) {
                const Vec3f origin = previous.getPos(0.0);
                if ((origin - start).norm() <= cfg_.corridor_line_max_length) {
                    previous_start = origin;
                }
            }
            size_t reachable = 0;
            for (size_t i = 1; i < guide_path.size(); ++i) {
                const auto &point = guide_path[i];
                const Vec3f advance = point - start;
                if (advance.norm() > cfg_.corridor_line_max_length ||
                    (point - gi_.goal_p).norm() < min_progress ||
                    !first_corridor.PointIsInside(point, 0.0) ||
                    !astar_ptr_->isBodyLineFree(start, point)) {
                    break;
                }
                const bool retraces = advance.dot(start - previous_start) < 0.0 &&
                    geometry_utils::pointLineSegmentDistance(point, previous_start, start) < cfg_.resolution;
                if (advance.norm() >= min_progress && !retraces) {
                    reachable = i;
                }
            }
            if (reachable == 0 || recovery_out_of_time()) {
                return false;
            }

            StatePVAJ restart_end = StatePVAJ::Zero();
            restart_end.col(0) = guide_path[reachable];
            vec_Vec3f restart_path(guide_path.begin(), guide_path.begin() + reachable + 1);
            vector<double> restart_stamp(guide_stamp.begin(), guide_stamp.begin() + reachable + 1);
            PolytopeVec restart_sfc{first_corridor};
            Trajectory candidate;
            TimeConsuming t_recovery_opt("t_recovery_opt", false);
            const bool solved = exp_traj_opt_->optimize(pos_init_state, restart_end, restart_path, restart_stamp,
                                                        restart_sfc, candidate);
            time_consuming_[EXP_TRAJ_OPT] += t_recovery_opt.stop();
            const double duration = candidate.getTotalDuration();
            StatePVAJ initial_state, final_state;
            if (!solved || !std::isfinite(duration) || duration < cfg_.sample_traj_dt ||
                !candidate.getState(0.0, initial_state) || !initial_state.allFinite() ||
                (initial_state.leftCols<3>() - pos_init_state.leftCols<3>()).cwiseAbs().maxCoeff() > 1e-5 ||
                !candidate.getState(duration, final_state) || !final_state.allFinite() ||
                (final_state.leftCols<3>() - restart_end.leftCols<3>()).cwiseAbs().maxCoeff() > 1e-5 ||
                std::isfinite(firstBlockedBodySample(*map_ptr_, cfg_, candidate, 0.0, duration)) ||
                recovery_out_of_time()) {
                return false;
            }

            out_traj = std::move(candidate);
            sfc = std::move(restart_sfc);
            pos_fina_state = restart_end;
            recovery_stop_time = 0.0;
            connected_goal = false;
            waypoint_time = -1.0;
            recovery_prefix_selected = true;
            out_exp_traj_info.setGoalConnectedFlag(false);
            record_exp_condition();
            ros_ptr_->info(" -- [SUPER] RECOVERY-PREFIX: advancing {:.2f} m before retrying the detour ({}).",
                           (restart_end.col(0) - start).norm(), reason);
            return true;
        };

        if (!temp_ret && !try_recovery_prefix("trajectory optimization failed")) {
            if (pass_through) {
                out_exp_traj_info.setGoalConnectedFlag(false);
                ros_ptr_->warn(" -- [SUPER] GOAL-PVA: requested passage could not be solved; goal still pending.");
            }
            ros_ptr_->warn(" -- [SUPER] OptimizationExpTrajInPolytopes for new path failed");
            return FAILED;
        }
        if (pass_through && connected_goal) {
            const double travel_time = out_traj.getTotalDuration();
            StatePVAJ waypoint_state;
            if (!std::isfinite(travel_time) || !out_traj.getState(travel_time, waypoint_state) ||
                !waypoint_state.allFinite() ||
                (waypoint_state.leftCols<3>() - pos_fina_state.leftCols<3>()).cwiseAbs().maxCoeff() > 1e-5) {
                out_exp_traj_info.setGoalConnectedFlag(false);
                ros_ptr_->warn(" -- [SUPER] GOAL-PVA: polynomial missed the requested boundary; goal still pending.");
                return FAILED;
            }
            const Trajectory stop = findClearBrake(*map_ptr_, cfg_, waypoint_state);
            if (stop.empty() || stop.getMaxVelRate() > plan_max_vel + 1e-6) {
                out_exp_traj_info.setGoalConnectedFlag(false);
                ros_ptr_->warn(" -- [SUPER] GOAL-PVA: no clear stop after the requested passage; goal still pending.");
                if (!try_recovery_prefix("waypoint stop unavailable")) {
                    return FAILED;
                }
            } else {
                waypoint_time = travel_time;
                out_traj.append(stop);
            }
        }
        /// WHTF-PLANDBG (round 15, temporary): does MINCO itself plan a low-speed dip near the start of a
        /// NEW-GOAL trajectory?  Print start velocity, minimum speed over the first 1.2 s, speed at 0.5 s
        /// and the trajectory duration, so the corner dip can be attributed to the plan or to the box.
        if (gi_.new_goal && !out_traj.empty()) {
            const double _dur = out_traj.getTotalDuration();
            const double _v0 = out_traj.getVel(0.0).norm();
            double _vmin = _v0;
            for (double _tt = 0.05; _tt <= std::min(1.2, _dur); _tt += 0.05) {
                _vmin = std::min(_vmin, out_traj.getVel(_tt).norm());
            }
            cout << " -- [SUPER] PLANDBG new_goal: dur=" << _dur << " v_start=" << _v0
                 << " v_min(1.2s)=" << _vmin
                 << " v(0.5s)=" << out_traj.getVel(std::min(0.5, _dur)).norm()
                 << " goal_dist=" << (gi_.goal_p - robot_state_.p).norm() << endl;
        }
        double replan_total_t = (ros_ptr_->getSimTime() - replan_process_start_WT);
        /// WHTF-REPLAN-TIME-LIMIT (patch 10): the same conflation as in ReplanOnce, with the same
        /// cost -- MEASURED 140 refusals in one sortie.  `replan_forward_dt` is a trajectory-time
        /// lookahead; the wall-clock budget is `replan_time_limit`.  See the long note there.
        if (replan_total_t > cfg_.replan_time_limit) {
            ros_ptr_->warn(" -- [SUPER] Replan over time({} s) > limit({} s)!!!! Return FAILED",
                           replan_total_t, cfg_.replan_time_limit);
            return FAILED;
        }

        double new_traj_WT = replan_process_start_WT;

        replan_process_start_TT = replan_process_start_WT - guide_pos_traj.start_WT;
        Trajectory old_exp_prefix;
        if (!last_exp_traj_info_.empty() &&
            !guide_pos_traj.getPartialTrajectoryByTime(replan_process_start_TT, replan_state_TT,
                                                       old_exp_prefix)) {
            ros_ptr_->error(" -- [SUPER] in [generateExpTraj]: getPartialTrajectoryByTime failed, force return");
            return FAILED;
        }
        Trajectory temp_exp_traj = old_exp_prefix + out_traj;
        temp_exp_traj.start_WT = new_traj_WT; //last_exp_traj_info.replan_start_WT ;

        // The inflated search shell is useful for auditing both parts of a candidate.
        if (cfg_.traj_clearance_check_mode > 0) {
            const double _dur = temp_exp_traj.getTotalDuration();
            const double _dt = std::max(1e-3, cfg_.traj_clearance_dt);
            int _viol = 0;
            double _first_t = -1.0;
            Vec3f _first_p = Vec3f::Zero();
            for (double _tt = 0.0; _tt <= _dur + 1e-9; _tt += _dt) {
                Vec3f _p = temp_exp_traj.getPos(_tt);
                if (map_ptr_->isOccupiedInflate(_p)) {
                    if (_viol == 0) { _first_t = _tt; _first_p = _p; }
                    _viol++;
                }
            }
            if (_viol > 0) {
                static double _last_log_wt = -1e9;
                const double _now = ros_ptr_->getSimTime();
                if (_now - _last_log_wt > 1.0) {
                    _last_log_wt = _now;
                    ros_ptr_->warn(" -- [SUPER] TRAJ-CLEARANCE: {} sample(s) of the new committed trajectory "
                                   "are inside the INFLATED map (first t={:.2f} s, p=[{:.2f},{:.2f},{:.2f}], "
                                   "dur={:.2f} s, mode={})",
                                   _viol, _first_t, _first_p.x(), _first_p.y(), _first_p.z(), _dur,
                                   cfg_.traj_clearance_check_mode);
                }
            }
        }

        if (cfg_.traj_clearance_check_mode >= 2) {
            const double duration = out_traj.getTotalDuration();
            if (!std::isfinite(duration) || duration < cfg_.sample_traj_dt) {
                return FAILED;
            }
            GridType block_type = GridType::UNDEFINED;
            const double t = firstBlockedBodySample(*map_ptr_, cfg_, out_traj, 0.0, duration, &block_type);
            if (std::isfinite(t)) {
                static double last_warning = -1e9;
                const double now = ros_ptr_->getSimTime();
                if (now - last_warning >= 1.0) {
                    last_warning = now;
                    const Vec3f p = out_traj.getPos(t);
                    ros_ptr_->warn(" -- [SUPER] BODY-CLEARANCE: blocked full trajectory at {:.2f} s "
                                   "p=[{:.2f},{:.2f},{:.2f}], radius={:.2f} m, grid={}.",
                                   t, p.x(), p.y(), p.z(), cfg_.robot_r, rog_map::GridTypeStr[block_type]);
                }
                if (!cfg_.fixed_goal_altitude || !cfg_.stop_at_trajectory_end) {
                    return FAILED;
                }
                // Keep a useful clear prefix when the far end becomes blocked.
                // The vehicle can advance to acquire more observations and still stop within the map.
                const double start_distance = (out_traj.getPos(0.0) - gi_.goal_p).norm();
                bool safe_prefix = false;
                for (int attempt = 0; attempt < 8; ++attempt) {
                    const double cut = t - 0.25 - 0.5 * attempt;
                    const bool out_of_time = replan_process_start_TT >= 0.0 &&
                        ros_ptr_->getSimTime() - replan_process_start_WT >= cfg_.replan_time_limit;
                    if (cut < 0.5 || out_of_time) {
                        break;
                    }
                    Trajectory brake = findClearBrake(*map_ptr_, cfg_, out_traj.getState(cut));
                    if (brake.empty()) {
                        brake = findClearGuideBrake(*map_ptr_, cfg_, out_traj, cut, t, cfg_.exp_traj_cfg.max_jerk);
                    }
                    if (brake.empty() || (brake.getPos(brake.getTotalDuration()) - gi_.goal_p).norm()
                        >= start_distance - 2.0 * cfg_.resolution) {
                        continue;
                    }
                    Trajectory prefix;
                    if (!out_traj.getPartialTrajectoryByTime(0.0, cut, prefix)) {
                        break;
                    }
                    Trajectory candidate = prefix + brake;
                    if (std::isfinite(firstBlockedBodySample(*map_ptr_, cfg_, candidate, 0.0,
                                                              candidate.getTotalDuration()))) {
                        continue;
                    }
                    out_traj = std::move(candidate);
                    temp_exp_traj = old_exp_prefix + out_traj;
                    temp_exp_traj.start_WT = new_traj_WT;
                    connected_goal = false;
                    waypoint_time = -1.0;
                    if (recovery_stop_time < 0.0) {
                        recovery_stop_time = cut;
                    }
                    out_exp_traj_info.setGoalConnectedFlag(false);
                    ros_ptr_->info(" -- [SUPER] SAFE-PREFIX: using {:.2f} s of clear path and a {:.2f} s stop.",
                                   cut, brake.getTotalDuration());
                    safe_prefix = true;
                    break;
                }
                if (!safe_prefix) {
                    if (!try_recovery_prefix("candidate blocked before a safe stop")) {
                        return FAILED;
                    }
                    temp_exp_traj = old_exp_prefix + out_traj;
                    temp_exp_traj.start_WT = new_traj_WT;
                }
            }
        }
        out_exp_traj_info.setSFC(sfc);
        {
            TimeConsuming t_viz("tviz", false);
            ros_ptr_->vizExpTraj(out_traj);
            time_consuming_[VISUALIZATION] += t_viz.stop();
        }

        if (!last_exp_traj_info.empty()) {
            StatePVAJ yaw_replan_state;
            if (!guide_yaw_traj.getState(replan_state_TT, yaw_replan_state)) {
                ros_ptr_->warn(" -- [SUPER] Invalid traj or eval t");
                return FAILED;
            }
            init_yaw = yaw_replan_state.row(0);
        }


        bool free_end{true};
        if (cfg_.goal_yaw_en && !isnan(gi_.goal_yaw) && connected_goal) {
            free_end = false;
            fina_yaw[0] = gi_.goal_yaw;
        }
        Trajectory new_traj, old_traj;

        if (!yaw_traj_opt_->optimize(init_yaw, fina_yaw, out_traj, new_traj, 3, false, free_end)) {
            ros_ptr_->error(" -- [SUPER] in [generateExpTraj]: YawTrajOpt failed, force return");
            return FAILED;
        }
        if (!last_exp_traj_info.empty()) {
            const double brake_start = last_exp_traj_info.getRecoveryStopTime();
            if (brake_start >= 0.0 && replan_process_start_WT + cfg_.replan_forward_dt >=
                    last_exp_traj_info.getStartWallTime() + brake_start) {
                const auto reference = guide_pos_traj.getState(replan_state_TT);
                const auto departure = out_traj.getState(0.0);
                const double heading_error = std::remainder(new_traj.getPos(0.0).x() - init_yaw[0], 2.0 * M_PI);
                const double heading_rate_error = new_traj.getVel(0.0).x() - init_yaw[1];
                if (!reference.allFinite() || !departure.allFinite() || !std::isfinite(heading_error) ||
                    !std::isfinite(heading_rate_error) || (reference - departure).cwiseAbs().maxCoeff() > 1e-5 ||
                    std::abs(heading_error) > 1e-5 || std::abs(heading_rate_error) > 1e-5) {
                    ros_ptr_->warn(" -- [SUPER] BRAKE-HANDOVER: rejected a discontinuous splice.");
                    return FAILED;
                }
            }
            if (!guide_yaw_traj.getPartialTrajectoryByTime(replan_process_start_TT, replan_state_TT,
                                                           old_traj)) {
                ros_ptr_->error(" -- [SUPER] in [generateExpTraj]: getPartialTrajectoryByTime failed, force return");
                return FAILED;
            }
        }

        const auto temp_yaw_traj = old_traj + new_traj;
        // check if part of the exp on last backup
        double on_backup_end_TT{-1}, on_backup_start_TT{-1};
        if (!last_exp_traj_info.empty() && replan_state_TT > cmd_traj_info_.getBackupTrajStartTT()) {
            on_backup_start_TT = cmd_traj_info_.getBackupTrajStartTT() - replan_process_start_TT;
            on_backup_end_TT = replan_state_TT - replan_process_start_TT;
        }
        out_exp_traj_info.setTrajectory(new_traj_WT, temp_exp_traj, temp_yaw_traj, on_backup_start_TT,
                                        on_backup_end_TT);
        if (recovery_stop_time >= 0.0) {
            out_exp_traj_info.setRecoveryStopTime(old_exp_prefix.getTotalDuration() + recovery_stop_time);
        }
        if (waypoint_time >= 0.0) {
            out_exp_traj_info.setGoalPassageTime(old_exp_prefix.getTotalDuration() + waypoint_time);
            ros_ptr_->info(" -- [SUPER] GOAL-PVA: candidate passage at {:.2f} s (speed {:.2f} m/s), "
                           "followed by a {:.2f} s stop.", out_exp_traj_info.getGoalPassageTime(),
                           out_traj.getVel(waypoint_time).norm(), out_traj.getTotalDuration() - waypoint_time);
        }

        latest_replan.setExpYawTraj(temp_yaw_traj);
        latest_replan.setExpTraj(temp_exp_traj);

        /// WHTF-DEBUG-AUDIT (2026-11-29): map-vs-trajectory audit.  For the committed trajectory, print how many
        /// samples have an OCCUPIED cell (prob map) or inflated-occupied cell (inf map) within 0.6 m, and the
        /// closest such cell.  If the closest occupied cell is far (>0.5 m) at a point where the trajectory later
        /// touches a trunk, the MAP lacked the obstacle; if it is ~0, the PLANNER ignored it.
        if (cfg_.debug_audit_period_s > 0.0) {
            static double _last_audit_wt = -1e9;
            const double _now = ros_ptr_->getSimTime();
            if (_now - _last_audit_wt >= cfg_.debug_audit_period_s) {
                _last_audit_wt = _now;
                const double _dur = temp_exp_traj.getTotalDuration();
                int _n_occ = 0, _n_inf = 0;
                double _min_occ = 1e9, _min_inf = 1e9;
                for (double _t = 0.0; _t <= _dur + 1e-9; _t += std::max(0.05, cfg_.resolution * 2.0)) {
                    const Vec3f _p = temp_exp_traj.getPos(_t);
                    Vec3f _near;
                    if (map_ptr_->getNearestCellIs(rog_map::GridType::OCCUPIED, _p, _near, 0.6)) {
                        _n_occ++;
                        _min_occ = std::min(_min_occ, (_near - _p).norm());
                    }
                    Vec3f _near_inf;
                    if (map_ptr_->getNearestInfCellIs(rog_map::GridType::OCCUPIED, _p, _near_inf, 0.6)) {
                        _n_inf++;
                        _min_inf = std::min(_min_inf, (_near_inf - _p).norm());
                    }
                }
                std::cout << " -- [SUPER] AUDIT sim=" << _now << " dur=" << _dur
                          << " n_occ=" << _n_occ << " n_inf=" << _n_inf
                          << " min_occ=" << (_min_occ > 1e8 ? -1.0 : _min_occ)
                          << " min_inf=" << (_min_inf > 1e8 ? -1.0 : _min_inf) << std::endl;
            }
        }

        return SUCCESS;
    }

    RET_CODE SuperPlanner::generateBackupTrajectory(ExpTraj &ref_exp_traj, BackupTraj &back_traj_info) {
        drone_state_mutex_.lock();
        back_traj_info.setRobotPos(robot_state_.p);
        drone_state_mutex_.unlock();
        TimeConsuming t_back_frontend("t_back_frontend", false);
        double total_dur = ref_exp_traj.getTotalDuration();
        double start_t = ros_ptr_->getSimTime() - ref_exp_traj.getStartWallTime();


        if (start_t > total_dur - 0.01) {
            if (cfg_.print_log) {
                ros_ptr_->info(" -- [SUPER] in [generateBackupTrajectory]: start_t > total_dur, return NO_NEED");
            }
            return NO_NEED;
        }

        Vec3f temp_point;
        double out_t;
        bool all_traj_visible{true};
        // 同时记录每一个点的刹车时间和刹车距离
        vector<double> min_stop_dis;
        vector<TimePosPair> eval_ps;
        Vec3f temp_vel;

        // 记录当前时刻到最远时刻的所有可视部分
        Vec3f last_pos = ref_exp_traj.getPos(start_t);
        for (out_t = start_t; out_t < total_dur; out_t += cfg_.sample_traj_dt) {
            temp_point = ref_exp_traj.getPos(out_t);
            if ((last_pos - temp_point).norm() < cfg_.resolution * 0.8) {
                continue;
            }
            last_pos = temp_point;
            temp_vel = ref_exp_traj.getVel(out_t);
            // Compute initial
            double v_norm = temp_vel.norm();
            min_stop_dis.push_back(v_norm * v_norm / 2.0 / cfg_.exp_traj_cfg.max_acc);
            eval_ps.push_back(std::pair<double, Vec3f>(out_t, temp_point));
            const double min_dis =
                    cfg_.sensing_horizon > 0 ? std::min(cfg_.sensing_horizon, cfg_.safe_corridor_line_max_length)
                                             : cfg_.safe_corridor_line_max_length;
            if (!map_ptr_->isLineFree(back_traj_info.getRobotPos(),
                                      temp_point,
                                      min_dis,
                                      cfg_.seed_line_neighbour)) {
                all_traj_visible = false;
                break;
            }
        }

        if (all_traj_visible) {
            back_traj_info.setEmpty();
            {
                double dur = ref_exp_traj.getTotalDuration();
                Vec3f seed_pt = ref_exp_traj.getPos(dur);
                Line line{back_traj_info.getRobotPos(), seed_pt};
                Polytope temp_poly;
                if (cg_ptr_->GeneratePolytopeFromLine(line, temp_poly)) {
                    back_traj_info.setSFC(temp_poly);
                    {
                        TimeConsuming t_viz("tviz", false);
                        ros_ptr_->vizBackupSfc(temp_poly);
                        time_consuming_[VISUALIZATION] += t_viz.stop();
                    }
                }
            }
            return FINISH;
        }
        Vec3f invisible_p = eval_ps.back().second;
        while (out_t > start_t) {
            out_t -= cfg_.sample_traj_dt;
            Vec3f out_p = ref_exp_traj.getPos(out_t);
            if ((out_p - invisible_p).norm() > cfg_.robot_r) {
                break;
            }
        }

        double seed_point_t = std::max(start_t, out_t);

        // TODO check this logic, comment on Dec. 13
        // if
        // 1) last exp traj has a backup traj
        // 2) last backup WT is larger than this term
        // 3) last exp is collision free
        // if (ref_exp_traj.back_traj_start_TT > 0 &&
        // seed_point_t < ref_exp_traj.back_traj_start_TT) {
        // return NO_NEED;
        // }


        Vec3f seed_point = ref_exp_traj.getPos(seed_point_t);

        Vec3f shifted_robot_p = shifted_sfc_start_pt_.norm()> 999?robot_state_.p:shifted_sfc_start_pt_;
        if (!map_ptr_->getNearestCellNot(GridType::OCCUPIED, shifted_robot_p, shifted_robot_p, 3.0)) {
            ros_ptr_->error(
                    " -- [SUPER] in [PlanFromRest] Local start point is deeply occupied, which should not happened.");
            latest_replan.setRetCode(SUPER_RET_CODE::SUPER_NO_START_POINT);
            return FAILED;
        }

        Line line{shifted_robot_p, seed_point};
        Polytope temp_poly;
        if (!cg_ptr_->GeneratePolytopeFromLine(line, temp_poly)) {
            ros_ptr_->warn(" -- [SUPER] GeneratePolytopeFromLine failed, force return");
            return FAILED;
        }
        Eigen::Vector3d inner;
        Eigen::Matrix3Xd vPoly;
        if (!geometry_utils::findInterior(temp_poly.GetPlanes(), inner)) {
            ros_ptr_->warn(" -- [SUPER] Cannot generate feasible backup sfc, force return");
            vec_Vec3f seed{back_traj_info.getRobotPos(), seed_point};
            return FAILED;
        }

        if (cfg_.use_fov_cut) {
            if (!fov_checker_->cutPolyByFov(robot_state_.p, robot_state_.q, seed_point,
                                            temp_poly)) {
                ros_ptr_->warn(" -- [SUPER] cutPolyByFov failed, force return");
                return FAILED;
            }
        }
        // cut by sensing horizon
        if (cfg_.sensing_horizon > 0 &&
            !fov_checker_->cutPolyBySensingHorizon(robot_state_.p, seed_point, cfg_.sensing_horizon,
                                                   temp_poly)) {
            ros_ptr_->warn(" -- [SUPER] cutPolyBySensingHorizon failed, force return");
            vec_Vec3f seed{back_traj_info.getRobotPos(), seed_point};
            return FAILED;
        }

        back_traj_info.setSFC(temp_poly);

        {
            TimeConsuming t_viz("tviz", false);
            ros_ptr_->vizBackupSfc(temp_poly);
            time_consuming_[VISUALIZATION] += t_viz.stop();
        }

//        Vec3f out_p = temp_point;
//        double t_R = 0.0;
        double eval_t = eval_ps.back().first + cfg_.sample_traj_dt;
        last_pos = eval_ps.back().second;
        while (temp_poly.PointIsInside(eval_ps.back().second) && eval_t < total_dur) {
            Vec3f cur_pos = ref_exp_traj.getPos(eval_t);

            if ((cur_pos - last_pos).norm() < cfg_.resolution * 0.8) {
                eval_t += cfg_.sample_traj_dt;
                continue;
            }
            temp_vel = ref_exp_traj.getVel(out_t);
            double v_norm = temp_vel.norm();
            min_stop_dis.push_back(v_norm * v_norm / 2.0 / cfg_.exp_traj_cfg.max_acc);
            eval_ps.emplace_back(eval_t, cur_pos);
            last_pos = cur_pos;
            eval_t += cfg_.sample_traj_dt;
        }
        eval_ps.pop_back();
        seed_point = eval_ps.back().second;
        seed_point_t = eval_ps.back().first;

        //        bool use_new{true};
        //        if (use_new) {
        double t0 = ros_ptr_->getSimTime() -
                    ref_exp_traj.getStartWallTime() + 0.01;
        double te = seed_point_t;
        //            cout << "t0: " << t0 << endl;
        //            cout << "te: " << te << endl;
        //            cout << "exp_traj_dur: " << ref_exp_traj.optimized_exp_traj.getTotalDuration() << endl;
        double vel_e_n = ref_exp_traj.getVel(te).norm();
        double heu_ts = std::max((t0 + te) / 2, te - vel_e_n / cfg_.back_traj_cfg.max_acc);
        double heu_dur = te - heu_ts;
        Vec3f heu_p = seed_point;
        time_consuming_[BACK_TRAJ_FRONTEND] = t_back_frontend.stop();
        TimeConsuming t_back_opt("t_back_opt", false);
        double opt_ts = heu_ts;
        Trajectory temp_pos_traj;
        auto sfc0 = back_traj_info.getSFC();
        bool temp_ret = back_traj_opt_->optimize(ref_exp_traj.posTraj(),
                                                 t0,
                                                 te,
                                                 heu_ts,
                                                 heu_p,
                                                 heu_dur,
                                                 back_traj_info.getSFC(),
                                                 temp_pos_traj,
                                                 opt_ts);
        time_consuming_[BACK_TRAJ_OPT] = t_back_opt.stop();

        {
            double init_ts;
            VecDf init_times;
            vec_Vec3f init_ps;
            back_traj_opt_->getInitValue(init_ts, init_times, init_ps);
            latest_replan.setBackupCondition(init_ts, init_times, init_ps,
                                             t0, te,
                                             back_traj_info.getSFC());
            Trajectory traj;
            double out_ts;
            back_traj_opt_->optimize(ref_exp_traj.posTraj(),
                                     t0,
                                     te,
                                     init_ts,
                                     sfc0,
                                     init_times,
                                     init_ps,
                                     traj,
                                     out_ts
            );

        }

        if (!temp_ret) {
            ros_ptr_->warn(" -- [SUPER] OptimizationBakTrajInPolytopes failed, force return");
            back_traj_info.setEmpty();
            return OPT_FAILED;
        } else {
            Vec4f yaw_init_vec = ref_exp_traj.getYawState(opt_ts).row(0);
            Vec4f yaw_goal{0, 0, 0, 0};
            bool free_end{true};
            if (cfg_.goal_yaw_en) {
                if (!isnan(gi_.goal_yaw)) {
                    free_end = false;
                    yaw_goal[0] = gi_.goal_yaw;
                }
            }
            Trajectory temp_yaw_traj;
            if (!yaw_traj_opt_->optimize(yaw_init_vec, yaw_goal, temp_pos_traj,
                                         temp_yaw_traj, 3, false, free_end)) {
                ros_ptr_->error(" -- [SUPER] in [generateBackupTrajectory] YawTrajOpt FAILD.");
                return OPT_FAILED;
            }


            if (opt_ts < t0) {
                ros_ptr_->error(" -- [SUPER] opt_ts {} < t0 {}", opt_ts, t0);
                return OPT_FAILED;
            }
            double new_ts_WT = ref_exp_traj.getStartWallTime() + opt_ts;
            const auto &committed_ts_WT = cmd_traj_info_.getBackupTrajStartTT();
            if (committed_ts_WT < cmd_traj_info_.getTotalDuration() && new_ts_WT < committed_ts_WT) {
                ros_ptr_->error(" -- [SUPER] new_ts_WT {} < committed_ts_WT {}", new_ts_WT, committed_ts_WT);
                return OPT_FAILED;
            }


            {
                TimeConsuming t_viz("tviz", false);
                ros_ptr_->vizBackupTraj(temp_pos_traj);
                time_consuming_[VISUALIZATION] += t_viz.stop();
            }

            back_traj_info.setTrajectory(new_ts_WT, opt_ts, temp_pos_traj, temp_yaw_traj);
            latest_replan.setBackupTraj(temp_pos_traj);
            latest_replan.setBackupYawTraj(temp_yaw_traj);
            return SUCCESS;
        }
        ros_ptr_->warn(" -- [SUPER] Cannot find backup traj start point.");
        return FAILED;
    }

    int SuperPlanner::getNearestFurtherGoalPoint(const vec_E<Vec3f> &goals, const Vec3f &start_pt) {
        if (goals.size() == 1) {
            return 0;
        }
        Vec3f a = start_pt, b;
        int min_id = 0;
        double min_dis = 1e10;
        for (long unsigned int i = 0; i < goals.size() - 1; i++) {
            b = goals[i];
            double dis = geometry_utils::pointLineSegmentDistance(start_pt, a, b);
            if (dis < min_dis) {
                min_dis = dis;
                min_id = i;
            }
            a = b;
        }
        return min_id;
    }

    void SuperPlanner::setPlanningGoal(const Vec3f &goal) {
        if (!gi_.has_goal || (goal - gi_.goal_p).norm() > 1e-6) {
            gi_.leg_start = gi_.has_goal ? gi_.goal_p : robot_state_.p;
            gi_.leg_start.z() = goal.z();
            gi_.has_goal = true;
        }
        gi_.goal_p = goal;
    }

    bool
    SuperPlanner::PathSearch(const Vec3f &start_pt, const Vec3f &goal,
                             const double &searching_horizon,
                             vec_Vec3f &path) {
        using namespace path_search;
        if (searching_horizon <= 0.0) {
            ros_ptr_->error(" -- [SUPER] Goal waypoints empty or searching horizon negative, force return.");
            return false;
        }

        // 1) check and shift pts
        // 		For start point, must be collision free
        const int plane = cfg_.fixed_goal_altitude ? HORIZONTAL : 0;
        const bool after_brake = plane && !cmd_traj_info_.empty() && last_exp_traj_info_.getRecoveryStopTime() >= 0.0;
        const int search_flags = plane | (after_brake ? PREFER_FORWARD : 0);
        rog_map::GridType start_type;
        start_type = map_ptr_->getGridType(start_pt);
        /// If the start_pt is obstacle in prob map, just shift it to the nearest free point.
        if (start_type == rog_map::GridType::OCCUPIED ||
            start_type == rog_map::GridType::OUT_OF_MAP) {
            ros_ptr_->warn(
                    " -- [SUPER] The start point in obstacle, this should not happen since the start point should be shift before pathsearch.");
            return false;
        }
        vec_Vec3f escape_path;
        Vec3f shifted_start_pt = start_pt;
        const auto inflated_start_type = map_ptr_->getInfGridType(start_pt);
        if (inflated_start_type == GridType::OCCUPIED ||
            (cfg_.frontend_in_known_free && inflated_start_type == GridType::UNKNOWN)) {
            int flag = ON_PROB_MAP | (cfg_.frontend_in_known_free ? UNKNOWN_AS_OCCUPIED : UNKNOWN_AS_FREE);
            RET_CODE ret = astar_ptr_->escapePathSearch(start_pt, flag | plane, escape_path);
            if (ret != REACH_HORIZON && ret != REACH_GOAL && ret != NO_NEED && cfg_.frontend_in_known_free) {
                ret = astar_ptr_->escapePathSearch(start_pt, ON_PROB_MAP | UNKNOWN_AS_FREE | plane, escape_path);
            }
            if (ret != REACH_HORIZON && ret != REACH_GOAL && ret != NO_NEED) {
                ros_ptr_->error(" -- [SUPER] Escape path search failed with [{}].", RET_CODE_STR[ret].c_str());
                return false;
            }
            if (!escape_path.empty()) {
                shifted_start_pt = escape_path.back();
            }
        }

        const Vec3f &temp_start_point = shifted_start_pt;
        // Keep the mission goal intact. Search within the current window and
        // feed the actual reachable endpoint to the trajectory optimizer.
        const Vec3f toward_goal = goal - temp_start_point;
        const double goal_distance = toward_goal.norm();
        const double local_range = std::max(cfg_.resolution, searching_horizon - 2.0 * cfg_.resolution);
        const auto inside_goal_window = [&](const Vec3f &point) {
            if (!map_ptr_->insideLocalMap(point)) {
                return false;
            }
            if (cfg_.traj_clearance_check_mode >= 2) {
                const Vec3f margin = Vec3f::Constant(cfg_.robot_r + cfg_.resolution);
                return map_ptr_->insideLocalMap(Vec3f(point - margin)) &&
                       map_ptr_->insideLocalMap(Vec3f(point + margin));
            }
            return true;
        };
        double reach = goal_distance > local_range ? local_range / goal_distance : 1.0;
        Vec3f local_goal = temp_start_point + reach * toward_goal;
        if (!inside_goal_window(local_goal)) {
            double lower = 0.0;
            double upper = reach;
            for (int i = 0; i < 16; ++i) {
                const double mid = (lower + upper) * 0.5;
                if (inside_goal_window(Vec3f(temp_start_point + mid * toward_goal))) {
                    lower = mid;
                } else {
                    upper = mid;
                }
            }
            const double margin = 2.0 * map_ptr_->getInfResolution();
            reach = std::max(0.0, lower - margin / goal_distance);
            local_goal = temp_start_point + reach * toward_goal;
        }

        // A rolling horizon should not carry a small height error for the
        // entire length of a horizontal leg. Use the requested level when it
        // fits in this window; the line check or A* still routes around obstacles.
        if (reach < 1.0 && toward_goal.head<2>().norm() > 2.0 * std::abs(toward_goal.z())) {
            Vec3f level_goal = local_goal;
            level_goal.z() = goal.z();
            if (map_ptr_->insideLocalMap(level_goal)) {
                local_goal = level_goal;
            }
        }

        if (plane && reach < 1.0 && (goal - gi_.goal_p).norm() < 1e-6) {
            // Project the rolling subgoal onto the mission leg. The moving
            // reference is still used for the splice, and A* can leave the leg.
            const Vec3f leg = goal - gi_.leg_start;
            if (leg.squaredNorm() > 1e-6) {
                const double phase = std::clamp((local_goal - gi_.leg_start).dot(leg) / leg.squaredNorm(), 0.0, 1.0);
                const Vec3f centerline = gi_.leg_start + phase * leg;
                if (inside_goal_window(centerline)) {
                    local_goal = centerline;
                }
            }
        }

        if (plane && reach < 1.0 && map_ptr_->getInfGridType(local_goal) == GridType::OCCUPIED) {
            const Vec3f preferred = local_goal;
            double best_distance = cfg_.corridor_bound_dis * cfg_.corridor_bound_dis;
            const double step = map_ptr_->getInfResolution();
            const int cells = static_cast<int>(std::ceil(cfg_.corridor_bound_dis / step));
            for (int dx = -cells; dx <= cells; ++dx) {
                for (int dy = -cells; dy <= cells; ++dy) {
                    const Vec3f candidate = preferred + Vec3f(dx * step, dy * step, 0.0);
                    const double distance = (candidate - preferred).squaredNorm();
                    if (distance < best_distance && inside_goal_window(candidate) &&
                        map_ptr_->getInfGridType(candidate) != GridType::OCCUPIED) {
                        best_distance = distance;
                        local_goal = candidate;
                    }
                }
            }
        }

        if (!plane && reach < 1.0 && map_ptr_->getInfGridType(local_goal) == GridType::OCCUPIED) {
            Vec3f free_goal;
            if (map_ptr_->getNearestInfCellIs(GridType::KNOWN_FREE, local_goal, free_goal,
                                               cfg_.corridor_bound_dis) && inside_goal_window(free_goal)) {
                local_goal = free_goal;
            }
        }

        const auto local_goal_type = map_ptr_->getInfGridType(local_goal);
        const bool direct = local_goal_type != GridType::OCCUPIED && local_goal_type != GridType::OUT_OF_MAP &&
            map_ptr_->isLineFree(temp_start_point, local_goal, true, cfg_.frontend_in_known_free) &&
            (!plane || cfg_.traj_clearance_check_mode < 2 ||
             astar_ptr_->isBodyLineFree(temp_start_point, local_goal));
        if (std::getenv("WHTF_GUIDE_DEBUG") != nullptr) {
            std::ostringstream log;
            log << std::fixed << std::setprecision(3)
                << "GUIDESEARCH wall=" << ros_ptr_->getSimTime() << " search=" << (direct ? "line" : "astar")
                << " start=" << temp_start_point.transpose() << " target=" << local_goal.transpose()
                << " cell=" << static_cast<int>(local_goal_type);
            std::cout << log.str() << std::endl;
        }
        const auto use_direct = [&]() {
            // Ray-cast the whole straight segment before avoiding grid stair steps. Keep
            // samples dense enough for SUPER's existing corridor seed-line search.
            path = escape_path;
            path.insert(path.begin(), start_pt);
            const Vec3f span = local_goal - temp_start_point;
            const double spacing = std::max(cfg_.resolution, cfg_.corridor_line_max_length * 0.5);
            const int segments = std::max(1, static_cast<int>(std::ceil(span.norm() / spacing)));
            for (int i = 1; i <= segments; ++i) {
                path.push_back(temp_start_point + span * (static_cast<double>(i) / segments));
            }
            return true;
        };
        if (direct && (!plane || cfg_.traj_clearance_check_mode < 2 ||
                       !astar_ptr_->hasNearbyObstacle(temp_start_point, local_goal))) {
            return use_direct();
        }

        int flag = ON_INF_MAP | (cfg_.frontend_in_known_free ? UNKNOWN_AS_OCCUPIED : UNKNOWN_AS_FREE) | DONT_USE_INF_NEIGHBOR;

        RET_CODE ret_code = astar_ptr_->pointToPointPathSearch(temp_start_point, local_goal, flag | search_flags, searching_horizon,
                                                               path, cfg_.astar_time_limit);

        if(ret_code == INIT_ERROR){
            gi_.goal_valid = false;
            return false;
        }
        //add may23, if failed on inf map, use prob map try again

        if (ret_code == NO_PATH) {
            flag = ON_PROB_MAP | (cfg_.frontend_in_known_free ? UNKNOWN_AS_OCCUPIED : UNKNOWN_AS_FREE) |
                   USE_INF_NEIGHBOR;
            fmt::print(fg(fmt::color::indian_red) | fmt::emphasis::bold,
                       " -- [Astar] Path search failed on inf map, try again on prob map.\n");
            ret_code = astar_ptr_->pointToPointPathSearch(temp_start_point, local_goal, flag | search_flags, searching_horizon,
                                                          path, cfg_.astar_time_limit);
            if (ret_code == SUCCESS || ret_code == REACH_HORIZON || ret_code == REACH_GOAL) {
                fmt::print(fg(fmt::color::lime_green) | fmt::emphasis::bold,
                           " -- [Astar] Path search on prob map success.\n");
            } else {
                fmt::print(fg(fmt::color::indian_red) | fmt::emphasis::bold,
                           " -- [Astar] Path search failed on prob map still failed.\n");
            }
        }
        // WHTF-UNKNOWN-FALLBACK: the conservative (unknown-as-occupied) search can legitimately fail while the
        // local map is still unknown.  Fall back to unknown-as-free rather than freezing the mission; the
        // conservative behaviour still applies wherever a known-free route exists.
        if (ret_code != REACH_HORIZON && ret_code != REACH_GOAL && ret_code != SUCCESS
                && cfg_.frontend_in_known_free) {
            flag = ON_INF_MAP | UNKNOWN_AS_FREE | DONT_USE_INF_NEIGHBOR;
            ret_code = astar_ptr_->pointToPointPathSearch(temp_start_point, local_goal, flag | search_flags,
                                                          searching_horizon, path, cfg_.astar_time_limit);
            if (ret_code != REACH_HORIZON && ret_code != REACH_GOAL && ret_code != SUCCESS) {
                flag = ON_PROB_MAP | UNKNOWN_AS_FREE | USE_INF_NEIGHBOR;
                ret_code = astar_ptr_->pointToPointPathSearch(temp_start_point, local_goal, flag | search_flags,
                                                              searching_horizon, path, cfg_.astar_time_limit);
            }
            if (ret_code == REACH_HORIZON || ret_code == REACH_GOAL || ret_code == SUCCESS) {
                ros_ptr_->warn(" -- [SUPER] Astar conservative search failed -> fallback UNKNOWN_AS_FREE.");
            }
        }
        if (ret_code != REACH_HORIZON && ret_code != REACH_GOAL) {
            if (direct) {
                return use_direct();
            }
            ros_ptr_->error(
                    " -- [SUPER] Path search failed with [{}], force return.\n", RET_CODE_STR[ret_code].c_str());
            return false;
        }
        if (!escape_path.empty()) {
            path.insert(path.begin(), escape_path.begin(), escape_path.end());
        }

        if (path.empty()) {
            ros_ptr_->warn(
                    " -- [SUPER] Path search failed with empty segments, force return.");
            return false;
        }
        if ((path.front() - start_pt).norm() > 1e-6) {
            path.insert(path.begin(), start_pt);
        }
        if (ret_code == REACH_GOAL) {
            path.push_back(local_goal);
        }
        return true;
    }


    void SuperPlanner::getRobotState(rog_map::RobotState &out) {
        robot_state_ = map_ptr_->getRobotState();
        out = robot_state_;
    }
}
