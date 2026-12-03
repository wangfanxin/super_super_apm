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


#ifndef SUPER_PLANNER_CONFIG_HPP
#define SUPER_PLANNER_CONFIG_HPP

#include <rog_map/rog_map_core/config.hpp>
#include <traj_opt/config.hpp>
#include <utils/header/yaml_loader.hpp>

namespace super_planner {
    using namespace traj_opt;
    using std::cout;
    using std::endl;

    class Config {
    public:
        enum YawMode{
            YAW_TO_VEL = 1,
            YAW_TO_GOAL = 2
        };

        traj_opt::Config exp_traj_cfg, back_traj_cfg;

        // Bool Params
        bool visualization_en{true};
        bool detailed_log_en{false};
        bool backup_traj_en;
        bool use_fov_cut, print_log;
        bool goal_vel_en,goal_yaw_en;
        /// PVA goal (patch_goal_pva.py): take the trajectory's terminal velocity/acceleration
        /// from the goal itself instead of forcing rest.  This is what lets a corner be crossed
        /// without stopping while the corner REMAINS the goal (so the waypoint is still visited).
        bool goal_pva_en;
        /// Start the rest-to-rest plan (PlanFromRest) from the MEASURED velocity
        /// instead of zero.  See super_planner.cpp's generateExpTraj comment.
        bool hot_start_en;
        bool fixed_goal_altitude;
        bool stop_at_trajectory_end;
        /// WHTF-HOTRATIO (patch 22, 2026-11-27): fraction of max_vel used to cap the injected start
        /// velocity.  0.6 (historical) makes every new trajectory start at 0.81 m/s at 1.35 max_vel,
        /// so the corner can never carry >=1 m/s no matter what the governor asks.
        double hot_start_vel_ratio;
        /// WHTF-GENERAL-BC (patch 17): hand the optimiser the MEASURED start velocity AND acceleration
        /// (and, through goal_pva_en, the goal's terminal velocity/acceleration) instead of assuming a
        /// rest boundary.  Default false keeps the delivered behaviour.
        bool general_bc_en;
        bool visual_process;
        bool frontend_in_known_free;

        double resolution;
        double planning_horizon;
        double receding_dis;
        /// 0 = off, 1 = audit the full candidate against the inflated A* map.
        /// 2 = audit and enforce the CIRI body footprint on the new polynomial.
        int traj_clearance_check_mode;
        /// WHTF-PERCEPTION-SLOW (2026-11-29): if >0, a guide that crosses UNKNOWN space is optimised with this
        /// max velocity cap (m/s) instead of the normal max_vel, to buy perception time.
        double perception_slow_vel;
        /// WHTF-DEBUG-AUDIT (2026-11-29): every N seconds (0=off) sample the committed trajectory against the
        /// prob/inf maps and print how close the nearest OCCUPIED cell is.  Used to answer whether a trajectory
        /// that ended up inside a trunk was planned "in a map that lacked it" or "against a map that had it".
        double debug_audit_period_s;
        double perception_unknown_ratio;
        double traj_clearance_dt;
        double emergency_max_jerk;
        /// WHTF-PVA-TAIL (patch 15): length (m) of a straight run-out appended past a PVA goal along the
        /// goal's terminal velocity, so the trajectory does not END on the corner.  0 = historical behaviour.
        double pva_tail_len;

        /// WHTF-KEEP-OLD-GOAL (patch 22, plan A): at a new-goal handover keep the committed trajectory up
        /// to its END (the previous corner) as the guide prefix, so the corner stays a guide point.
        bool keep_old_goal_guide;
        /// WHTF-HANDOVER-POLICY: "defer" (historical: fly the old committed trajectory to its end, then
        /// PlanFromRest from the MEASURED state) or "splice" (replan immediately on the new goal, starting
        /// from the OLD COMMITTED trajectory's state and keeping the old trajectory as the guide prefix).
        std::string handover_policy;
        bool guide_cache_en;
        double guide_cache_max_age;
        /// WHTF-ADAPTIVE-TAIL (patch 20): choose the run-out direction/length from the map's free space
        /// instead of always following goal_v.  Only active when pva_tail_len > 0.
        bool pva_tail_adaptive;
        double safe_corridor_line_max_length;
        // for fov cut
        double sensing_horizon;

        // Planning Params
        int obs_skip_num;
        double corridor_bound_dis, corridor_line_max_length;
        double replan_forward_dt;
        /// WHTF-REPLAN-TIME-LIMIT (patch 10): the WALL-CLOCK budget for one re-plan, in seconds.
        /// Upstream compares the computation time against `replan_forward_dt`, which is the
        /// TRAJECTORY-TIME lookahead (super_planner.cpp: replan_state_TT = start_TT + forward_dt).
        /// Those are different quantities: with the lookahead at 0.1 s the planner was discarding
        /// plans it had already finished whenever the host was even slightly loaded (measured:
        /// 123 + 140 refusals in missionA-kwC-01-01, which froze the published reference for up to
        /// 5.5 s at a time).  See docs/FLIGHT-ANALYSIS.md section 78.
        double replan_time_limit;
        double sample_traj_dt;
        double robot_r;
        // WHTF-ASTAR-BUDGET (2026-12-02): configurable A* point-to-point search budget (default 0.1 = upstream).
        double astar_time_limit;
        int iris_iter_num;

        int mpc_horizon{};

        double yaw_dot_max;
        bool yaw_tangent_tracking;
        // Yaw mode: 1 heading to velocity, 2 heading to goal
        int yaw_mode = YAW_TO_VEL;

        rog_map::vec_E<rog_map::Vec3i> seed_line_neighbour;
        struct BodySampleCell {
            rog_map::Vec3i index;
            rog_map::Vec3f displacement;
        };
        rog_map::vec_E<BodySampleCell> body_sample_cells;

        Config() = default;
        Config(const std::string & cfg_path) {
            yaml_loader::YamlLoader loader(cfg_path);
            exp_traj_cfg = traj_opt::Config(cfg_path, "exp_traj");
            loader.LoadParam("super_planner/emergency_max_jerk", emergency_max_jerk, exp_traj_cfg.max_jerk);
            back_traj_cfg = traj_opt::Config(cfg_path, "backup_traj");
            loader.LoadParam("super_planner/print_log", print_log, false);
            loader.LoadParam("super_planner/detailed_log_en", detailed_log_en, false);
            loader.LoadParam("super_planner/visualization_en", visualization_en, false);
            loader.LoadParam("super_planner/backup_traj_en", backup_traj_en, false);
            loader.LoadParam("super_planner/goal_vel_en", goal_vel_en, false);
            loader.LoadParam("super_planner/goal_yaw_en", goal_yaw_en, false);
            loader.LoadParam("super_planner/goal_pva_en", goal_pva_en, false);
            loader.LoadParam("super_planner/hot_start_en", hot_start_en, false);
            loader.LoadParam("super_planner/fixed_goal_altitude", fixed_goal_altitude, false);
            loader.LoadParam("super_planner/stop_at_trajectory_end", stop_at_trajectory_end, false);
            loader.LoadParam("super_planner/hot_start_vel_ratio", hot_start_vel_ratio, 0.6);
            loader.LoadParam("super_planner/general_bc_en", general_bc_en, false);
            loader.LoadParam("super_planner/visual_process", visual_process, false);
            loader.LoadParam("super_planner/use_fov_cut", use_fov_cut, false);
            loader.LoadParam("super_planner/frontend_in_known_free", frontend_in_known_free, false);
            loader.LoadParam("super_planner/safe_corridor_line_max_length", safe_corridor_line_max_length, 3.0);
            loader.LoadParam("super_planner/sensing_horizon", sensing_horizon, 3.0);
            loader.LoadParam("super_planner/obs_skip_num", obs_skip_num, 1);
            loader.LoadParam("super_planner/replan_forward_dt", replan_forward_dt, 0.3);
            loader.LoadParam("super_planner/replan_time_limit", replan_time_limit, 0.35);
            loader.LoadParam("super_planner/corridor_bound_dis", corridor_bound_dis, 3.0);
            loader.LoadParam("super_planner/corridor_line_max_length", corridor_line_max_length, 3.0);
            loader.LoadParam("super_planner/planning_horizon", planning_horizon, 10.0);
            loader.LoadParam("super_planner/receding_dis", receding_dis, 5.0);
            loader.LoadParam("super_planner/traj_clearance_check_mode", traj_clearance_check_mode, 0);
            loader.LoadParam("super_planner/perception_slow_vel", perception_slow_vel, 0.0);
            loader.LoadParam("super_planner/debug_audit_period_s", debug_audit_period_s, 0.0);
            loader.LoadParam("super_planner/perception_unknown_ratio", perception_unknown_ratio, 0.15);
            loader.LoadParam("super_planner/traj_clearance_dt", traj_clearance_dt, 0.05);
            loader.LoadParam("super_planner/pva_tail_len", pva_tail_len, 0.0);
            loader.LoadParam("super_planner/keep_old_goal_guide", keep_old_goal_guide, false);
            loader.LoadParam("super_planner/handover_policy", handover_policy, std::string("defer"));
            loader.LoadParam("super_planner/guide_cache_en", guide_cache_en, false);
            loader.LoadParam("super_planner/guide_cache_max_age", guide_cache_max_age, 1.0);
            loader.LoadParam("super_planner/pva_tail_adaptive", pva_tail_adaptive, false);
            loader.LoadParam("super_planner/robot_r", robot_r, 0.3);
            loader.LoadParam("super_planner/astar_time_limit", astar_time_limit, 0.1);
            loader.LoadParam("super_planner/iris_iter_num", iris_iter_num, 1);
            loader.LoadParam("super_planner/yaw_mode", yaw_mode, 1);
            loader.LoadParam("super_planner/mpc_horizon", mpc_horizon, 1);
            loader.LoadParam("super_planner/yaw_dot_max", yaw_dot_max, 3.14);
            loader.LoadParam("super_planner/yaw_tangent_tracking", yaw_tangent_tracking, false);

            loader.LoadParam("rog_map/resolution", resolution, 0.01, true);

            sample_traj_dt = resolution / exp_traj_cfg.max_vel;

            int step = ceil(robot_r / resolution);
            for (int x = -step; x <= step; x++) {
                for (int y = -step; y <= step; y++) {
                    for (int z = -step; z <= step; z++) {
                        if (x * x + y * y + z * z <= step * step) {
                            seed_line_neighbour.push_back({x, y, z});
                        }
                        const rog_map::Vec3i index(x, y, z);
                        const rog_map::Vec3f displacement = resolution * index.cast<double>();
                        // The query point can be anywhere inside its containing voxel.
                        const auto nearest = (displacement.array().abs() - 0.5 * resolution).max(0.0);
                        if (nearest.square().sum() <= robot_r * robot_r) {
                            body_sample_cells.push_back({index, displacement});
                        }
                    }
                }
            }
            std::sort(seed_line_neighbour.begin(), seed_line_neighbour.end(),
                      [](const auto& a, const auto& b) {
                          return a[0] * a[0] + a[1] * a[1] + a[2] * a[2] < b[0] * b[0] + b[1] * b[1] + b[2] * b[2];
                      });
        }


    };
}

#endif
