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

#include <path_search/astar.h>

#include <algorithm>
#include <array>
#include <cmath>

using namespace color_text;
using namespace super_utils;

namespace path_search {
    using namespace rog_map;


    Astar::Astar(const std::string &cfg_path,
                 const ros_interface::RosInterface::Ptr &ros_ptr,
                 rog_map::ROGMapROS::Ptr rm) : ros_ptr_(ros_ptr), map_ptr_(rm) {
        cfg_ = PathSearchConfig(cfg_path);
        cout << rog_map::GREEN << " -- [RM] Init Astar-map." << rog_map::RESET << endl;
        int map_buffer_size = cfg_.map_voxel_num(0) * cfg_.map_voxel_num(1) * cfg_.map_voxel_num(2);
        grid_node_buffer_.resize(map_buffer_size);
        for (auto &i: grid_node_buffer_) {
            i = new GridNode;
            i->rounds = 0;
        }
        cout << rog_map::BLUE << "\tmap index size: " << cfg_.map_size_i.transpose() << rog_map::RESET << endl;
        cout << rog_map::BLUE << "\tmap vox_num: " << cfg_.map_voxel_num.transpose() << rog_map::RESET << endl;
        int test_num = 100;
        for (int i = -test_num; i <= test_num; i++) {
            for (int j = -test_num; j <= test_num; j++) {
                for (int k = -test_num; k <= test_num; k++) {
                    rog_map::Vec3i delta(i, j, k);
                    sorted_pts.push_back(delta);
                }
            }
        }
        sort(sorted_pts.begin(), sorted_pts.end(),
             [](const rog_map::Vec3i &pt1, const rog_map::Vec3i &pt2) {
                 double dist1 = pt1.x() * pt1.x() + pt1.y() * pt1.y() + pt1.z() * pt1.z();
                 double dist2 = pt2.x() * pt2.x() + pt2.y() * pt2.y() + pt2.z() * pt2.z();
                 return dist1 < dist2;
             });
    }

    RET_CODE
    Astar::setup(const Vec3f &start_pt, const Vec3f &goal_pt, const int &flag, const double &searching_horizon) {
        md_.start_pt = start_pt;
        md_.goal_pt = goal_pt;
        md_.mission_rcv_WT = ros_ptr_->getSimTime();
        md_.searching_horizon = searching_horizon;
        md_.use_inf_map = flag & ON_INF_MAP;
        md_.use_prob_map = flag & ON_PROB_MAP;
        md_.unknown_as_occ = flag & UNKNOWN_AS_OCCUPIED;
        md_.unknown_as_free = flag & UNKNOWN_AS_FREE;
        md_.use_inf_neighbor = flag & USE_INF_NEIGHBOR;
        md_.horizontal = flag & HORIZONTAL;
        if (flag & DONT_USE_INF_NEIGHBOR) {
            md_.use_inf_neighbor = false;
        }
        if ((md_.use_inf_map && md_.use_prob_map) ||
            (!md_.use_inf_map && !md_.use_prob_map)) {
            cout << YELLOW << " -- [A*] " << RET_CODE_STR[INIT_ERROR]
                 << ": cannot use both inf map and prob map." << RESET << endl;
            return INIT_ERROR;
        }
        if (md_.unknown_as_occ && md_.unknown_as_free) {
            cout << YELLOW << " -- [A*] " << RET_CODE_STR[INIT_ERROR]
                 << ": cannot use both unknown_as_occupied and unknown_as_free." << RESET << endl;
            return INIT_ERROR;
        }
        if (md_.use_prob_map) {
            md_.resolution = map_ptr_->getResolution();
        } else {
            md_.resolution = map_ptr_->getInfResolution();
        }
        if (searching_horizon > 0) {
            md_.local_map_center_d = start_pt;
        } else {
            md_.local_map_center_d = (start_pt + goal_pt) / 2;
        }

        posToGlobalIndex(md_.local_map_center_d, md_.local_map_center_id_g);
        md_.local_map_min_d = md_.local_map_center_d - md_.resolution * cfg_.map_size_i.cast<double>();
        md_.local_map_max_d = md_.local_map_center_d + md_.resolution * cfg_.map_size_i.cast<double>();;
        if (cfg_.visual_process||cfg_.debug_visualization_en) {
            ros_ptr_->vizAstarBoundingBox(md_.local_map_min_d, md_.local_map_max_d);
        }

        return SUCCESS;
    }

    double Astar::getHeu(GridNodePtr node1, GridNodePtr node2, int type) const {
        switch (type) {
            case DIAG: {
                double dx = std::abs(node1->id_g(0) - node2->id_g(0));
                double dy = std::abs(node1->id_g(1) - node2->id_g(1));
                double dz = std::abs(node1->id_g(2) - node2->id_g(2));

                double h = 0.0;
                int diag = std::min(std::min(dx, dy), dz);
                dx -= diag;
                dy -= diag;
                dz -= diag;

                if (dx == 0) {
                    h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * std::min(dy, dz) + 1.0 * std::abs(dy - dz);
                }
                if (dy == 0) {
                    h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * std::min(dx, dz) + 1.0 * std::abs(dx - dz);
                }
                if (dz == 0) {
                    h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * std::min(dx, dy) + 1.0 * std::abs(dx - dy);
                }
                return tie_breaker_ * h;
            }
            case MANH: {
                double dx = std::abs(node1->id_g(0) - node2->id_g(0));
                double dy = std::abs(node1->id_g(1) - node2->id_g(1));
                double dz = std::abs(node1->id_g(2) - node2->id_g(2));

                return tie_breaker_ * (dx + dy + dz);
            }
            case EUCL: {
                return tie_breaker_ * (node2->id_g - node1->id_g).cast<double>().norm();
            }
            default: {
                fmt::print(fg(fmt::color::indian_red), " -- [A*] Wrong hue type.\n");
                return 0;
            }
        }
    }

    int Astar::getLocalIndexHash(const Vec3i &id_in) const {
        rog_map::Vec3i id = id_in - md_.local_map_center_id_g + cfg_.map_size_i;
        return id(0) * cfg_.map_voxel_num(1) * cfg_.map_voxel_num(2) +
               id(1) * cfg_.map_voxel_num(2) +
               id(2);
    }

    void Astar::posToGlobalIndex(const rog_map::Vec3f &pos, rog_map::Vec3i &id_g) const {
        if (md_.use_inf_map) {
            map_ptr_->infMapPosToGlobalIndex(pos, id_g);
        } else if (md_.use_prob_map) {
            map_ptr_->probMapPosToGlobalIndex(pos, id_g);
        } else {
            throw std::runtime_error(" -- [A*] Map type not defined.");
        }
    }

    void Astar::globalIndexToPos(const rog_map::Vec3i &id_g, rog_map::Vec3f &pos) const {
        if (md_.use_inf_map) {
            map_ptr_->infMapGlobalIndexToPos(id_g, pos);
        } else if (md_.use_prob_map) {
            map_ptr_->probMapGlobalIndexToPos(id_g, pos);
        } else {
            throw std::runtime_error(" -- [A*] Map type not defined.");
        }
    }

    bool Astar::insideLocalMap(const rog_map::Vec3f &pos) const {
        rog_map::Vec3i id_g;
        posToGlobalIndex(pos, id_g);
        return insideLocalMap(id_g);
    }

    bool Astar::insideLocalMap(const rog_map::Vec3i &id_g) const {
        rog_map::Vec3i delta = id_g - md_.local_map_center_id_g;
        if (fabs(delta.x()) > cfg_.map_size_i.x() ||
            fabs(delta.y()) > cfg_.map_size_i.y() ||
            fabs(delta.z()) > cfg_.map_size_i.z()) {
            return false;
        }
        return true;
    }

    void Astar::setVisualProcessEn(const bool &en) {
        cfg_.visual_process = en;
    }

    void Astar::retrievePath(GridNodePtr current, vector<GridNodePtr> &path) {
        path.push_back(current);
        while (current->father_ptr != NULL) {
            current = current->father_ptr;
            path.push_back(current);
        }
    }

    void Astar::ConvertNodePathToPointPath(const vector<GridNodePtr> &node_path, rog_map::vec_Vec3f &point_path) {
        point_path.clear();
        for (auto ptr: node_path) {
            rog_map::Vec3f pos;
            globalIndexToPos(ptr->id_g, pos);
            if (md_.horizontal) {
                pos.z() = md_.start_pt.z();
            }
            point_path.push_back(pos);
        }
        reverse(point_path.begin(), point_path.end());
        if (md_.horizontal && !point_path.empty()) {
            // The first lattice center may have less clearance than the exact
            // splice point or held reference, even though both share a cell.
            point_path.front() = md_.start_pt;
        }
    }

    void Astar::setFineInfNeighbors(const int &neighbor_step) {
        neighbor_list.clear();
        for (int i = -neighbor_step; i <= neighbor_step; i++) {
            for (int j = -neighbor_step; j <= neighbor_step; j++) {
                for (int k = -neighbor_step; k <= neighbor_step; k++) {
                    if (i == 0 && j == 0 && k == 0) {
                        continue;
                    }
                    if (i * i + j * j + k * k > neighbor_step * neighbor_step) {
                        continue;
                    }
                    neighbor_list.emplace_back(i, j, k);
                }
            }
        }
    }

    rog_map::vec_Vec3i Astar::bodyClearanceCells(const rog_map::Vec3f &start, const rog_map::Vec3f &end,
                                               const rog_map::Vec3i &origin, bool edge_only) const {
        const Vec3f margin = Vec3f::Constant(robot_body_radius_);
        Vec3i first, last;
        map_ptr_->probMapPosToGlobalIndex(start.cwiseMin(end) - margin, first);
        map_ptr_->probMapPosToGlobalIndex(start.cwiseMax(end) + margin, last);
        const Vec3f segment = end - start;
        const double length_squared = segment.squaredNorm();
        // Use the same touching tolerance as CIRI's test against obstacle centers.
        const double radius = std::max(0.0, robot_body_radius_ - 1e-9);
        const double radius_squared = radius * radius;
        vec_Vec3i offsets;
        for (int x = first.x(); x <= last.x(); ++x) {
            for (int y = first.y(); y <= last.y(); ++y) {
                for (int z = first.z(); z <= last.z(); ++z) {
                    const Vec3i index(x, y, z);
                    Vec3f center;
                    map_ptr_->probMapGlobalIndexToPos(index, center);
                    const Vec3f from_start = center - start;
                    if (edge_only && (from_start.squaredNorm() < radius_squared ||
                                      (center - end).squaredNorm() < radius_squared)) {
                        // These cells have already been covered by the node checks.
                        continue;
                    }
                    const double t = length_squared > 0.0
                        ? std::clamp(from_start.dot(segment) / length_squared, 0.0, 1.0)
                        : 0.0;
                    if ((from_start - t * segment).squaredNorm() < radius_squared) {
                        offsets.push_back(index - origin);
                    }
                }
            }
        }
        return offsets;
    }

    bool Astar::leavesInitialShadow(const rog_map::ROGMap &map, const rog_map::Vec3i &cell,
                                    const Vec3f &start, const Vec3f &point,
                                    const Vec3f &direction, double radius) {
        Vec3f center;
        map.probMapGlobalIndexToPos(cell, center);
        const double initial_distance = (start - center).head<2>().squaredNorm();
        return initial_distance < radius * radius &&
               (point - center).head<2>().squaredNorm() >= initial_distance - 1e-8 &&
               (point - center).head<2>().dot(direction.head<2>()) >= -1e-8;
    }

    bool Astar::bodyCellsClear(const rog_map::vec_Vec3i &offsets, const rog_map::Vec3i &origin,
                               const Vec3f &start, const Vec3f &point, const Vec3f &direction) const {
        return std::none_of(offsets.begin(), offsets.end(), [&](const Vec3i &offset) {
            Vec3i index = origin + offset;
            const auto type = map_ptr_->getGridType(index);
            return type == OCCUPIED || type == OUT_OF_MAP ||
                   (check_horizontal_body_ && offset.z() == 0 && type == UNKNOWN &&
                    map_ptr_->isUnknownUnderObstacle(index, 2.0 * (robot_body_radius_ + map_ptr_->getResolution())) &&
                    (direction.head<2>().squaredNorm() < 1e-8 ||
                     !leavesInitialShadow(*map_ptr_, index, start, point, direction, robot_body_radius_)));
        });
    }

    bool Astar::isBodyLineFree(const rog_map::Vec3f &start, const rog_map::Vec3f &end) const {
        if (!start.allFinite() || !end.allFinite() ||
            !map_ptr_->insideLocalMap(start) || !map_ptr_->insideLocalMap(end)) {
            return false;
        }
        const Vec3f span = end - start;
        // Bound each search box even for the long straight-line shortcut.
        const int sections = std::max(1, static_cast<int>(std::ceil(span.norm())));
        const Vec3f step = span / sections;
        Vec3f first = start;
        for (int i = 1; i <= sections; ++i) {
            const Vec3f last = i == sections ? end : start + step * i;
            Vec3i origin;
            map_ptr_->probMapPosToGlobalIndex(first, origin);
            if (!bodyCellsClear(bodyClearanceCells(first, last, origin, false), origin, start, first, last - first)) {
                return false;
            }
            first = last;
        }
        return true;
    }

    bool Astar::hasNearbyObstacle(const Vec3f &start, const Vec3f &end) const {
        const Vec3f span = end - start;
        const double length = span.head<2>().norm();
        if (length < 1e-6) {
            return false;
        }
        const double res = map_ptr_->getInfResolution();
        const Vec3f side(-span.y() / length, span.x() / length, 0.0);
        const int count = std::max(1, static_cast<int>(std::ceil(length / res)));
        for (int i = 0; i <= count; ++i) {
            const Vec3f p = start + (double(i) / count) * span;
            for (double offset = res; offset < 2.0 * robot_body_radius_; offset += res) {
                if (map_ptr_->getInfGridType(Vec3f(p + offset * side)) == OCCUPIED ||
                    map_ptr_->getInfGridType(Vec3f(p - offset * side)) == OCCUPIED) {
                    return true;
                }
            }
        }
        return false;
    }


    RET_CODE Astar::pointToPointPathSearch(const rog_map::Vec3f &start_pt, const rog_map::Vec3f &end_pt,
                                           const int &flag, const double &searching_horizon,
                                           rog_map::vec_Vec3f &out_path, const double &time_out) {
        RET_CODE setup_ret = setup(start_pt, end_pt, flag, searching_horizon);
        if (setup_ret != SUCCESS) {
            return setup_ret;
        }
        out_path.clear();
        double time_1 = ros_ptr_->getSimTime();
        ++rounds_;
        /// 2) Switch both start and end point to local map

        rog_map::Vec3f hit_pt;
        rog_map::Vec3f local_start_pt, local_end_pt;
        bool start_pt_out_local_map = false;
        const bool end_pt_out_local_map = !insideLocalMap(end_pt);

        local_start_pt = start_pt;
        local_end_pt = end_pt;

        if (!insideLocalMap(start_pt)) {
            ros_ptr_->warn(" -- [A*] Start point [{}] is out of local map, find a waypoint to the map edge.",
                           start_pt.transpose());
            if (rog_map::lineIntersectBox(start_pt, md_.local_map_center_d, md_.local_map_min_d,
                                          md_.local_map_max_d, hit_pt)) {
                rog_map::Vec3f dir = (hit_pt - start_pt).normalized();
                double dis = (hit_pt - start_pt).norm();
                local_start_pt = start_pt + dir * (dis + md_.resolution * 2);
                start_pt_out_local_map = true;
                if (!map_ptr_->getNearestInfCellNot(OCCUPIED, local_start_pt,
                                                    local_start_pt, 3.0)) {
                    if (cfg_.visual_process || cfg_.debug_visualization_en) {
                        ros_ptr_->vizAstarPoints(local_start_pt, Color::Orange(),
                                                 "local_start_pt",
                                                 0.3, 1);
                    }
                    cout << rog_map::RED <<
                         " -- [A*] " << RET_CODE_STR[INIT_ERROR]
                         << " : start point deeply occupied, cannot find feasible path.\n" << rog_map::RESET << endl;
                    return INIT_ERROR;
                }
            }
        }

        if (end_pt_out_local_map) {
            rog_map::Vec3f seed_pt = start_pt_out_local_map ? md_.local_map_center_d : start_pt;
            if (rog_map::lineIntersectBox(end_pt, seed_pt, md_.local_map_min_d, md_.local_map_max_d,
                                          hit_pt)) {
                rog_map::Vec3f dir = (hit_pt - end_pt).normalized();
                double dis = (hit_pt - end_pt).norm();
                local_end_pt = end_pt + dir * (dis + 2.5);

                if (!map_ptr_->getNearestInfCellNot(OCCUPIED, local_end_pt, local_end_pt, 2.0)) {
                    ros_ptr_->error(
                            " -- [A*] Error with: {}, Goal point [{}] deeply occupied, cannot find feasible path.",
                            RET_CODE_STR[INIT_ERROR],
                            local_end_pt.transpose());
                    if (cfg_.visual_process || cfg_.debug_visualization_en) {
                        ros_ptr_->vizAstarPoints(local_end_pt, Color::Red(), "local_end_pt",
                                                 0.5,
                                                 1);
                    }
                    return INIT_ERROR;
                }
            }
        }

        if (cfg_.visual_process) {
            ros_ptr_->vizAstarPoints(local_start_pt, Color::Orange(), "local_start_pt",
                                     0.3,
                                     1);
            ros_ptr_->vizAstarPoints(local_end_pt, Color::Green(), "local_end_pt", 0.3,
                                     1);
        }
        if (md_.horizontal) {
            local_start_pt.z() = start_pt.z();
            local_end_pt.z() = start_pt.z();
        }
        rog_map::Vec3i start_idx, end_idx;
        posToGlobalIndex(local_start_pt, start_idx);
        posToGlobalIndex(local_end_pt, end_idx);
        if (cfg_.visual_process) {
            ros_ptr_->vizAstarPoints(local_start_pt, Color::Orange(), "local_start_pt", 0.3, 1);
            ros_ptr_->vizAstarPoints(local_end_pt, Color::Green(), "local_end_pt", 0.3, 1);
        }
        if (!insideLocalMap(start_idx) || !insideLocalMap(end_idx)) {
            cout << rog_map::RED << " -- [RM] Start or end point is out of local map, which should not happen." <<
                 rog_map::RESET
                 << endl;
            ros_ptr_->error(" -- [RM] Start [{}] or end point [{}] is out of local map, which should not happen.",
                            local_start_pt.transpose(),
                            local_end_pt.transpose()
                            );
            if(cfg_.visual_process || cfg_.debug_visualization_en) {
                ros_ptr_->vizAstarPoints(local_start_pt, Color::Orange(), "local_start_pt", 0.3, 1);
                ros_ptr_->vizAstarPoints(local_end_pt, Color::Green(), "local_end_pt", 0.3, 1);
            }
            return INIT_ERROR;
        }

        const bool check_body = md_.horizontal && check_horizontal_body_;
        const bool prefer_forward = check_body && (flag & PREFER_FORWARD);
        const Vec3f goal_span = local_end_pt - local_start_pt;
        const Vec3f forward = goal_span / std::max(goal_span.norm(), 1e-6);
        Vec3i fine_origin = Vec3i::Zero();
        int fine_cells_per_step = 1;
        vec_Vec3i node_cells;
        std::array<vec_Vec3i, 9> edge_cells;
        vec_Vec3f initial_shadows;
        vec_Vec3f clearance_offsets;
        std::vector<float> clearance_cost;
        const double preference_range = 2.0 * robot_body_radius_;
        if (check_body) {
            // ROG makes the inflated resolution an integer multiple of the fine resolution.
            // A single set of offsets therefore represents every edge at this flight height.
            fine_cells_per_step = std::lround(md_.resolution / map_ptr_->getResolution());
            Vec3f reference;
            globalIndexToPos(start_idx, reference);
            reference.z() = md_.start_pt.z();
            map_ptr_->probMapPosToGlobalIndex(reference, fine_origin);
            node_cells = bodyClearanceCells(reference, reference, fine_origin, false);
            Vec3i start_fine;
            map_ptr_->probMapPosToGlobalIndex(md_.start_pt, start_fine);
            const auto start_cells = bodyClearanceCells(md_.start_pt, md_.start_pt, start_fine, false);
            for (const auto &offset : start_cells) {
                if (offset.z() != 0) {
                    continue;
                }
                const Vec3i index = start_fine + offset;
                if (map_ptr_->isUnknownUnderObstacle(index, 2.0 * (robot_body_radius_ + map_ptr_->getResolution()))) {
                    Vec3f center;
                    map_ptr_->probMapGlobalIndexToPos(index, center);
                    initial_shadows.push_back(center);
                }
            }
            for (int dx = -1; dx <= 1; ++dx) {
                for (int dy = -1; dy <= 1; ++dy) {
                    if (dx == 0 && dy == 0) {
                        continue;
                    }
                    const Vec3f neighbor = reference + md_.resolution * Vec3f(dx, dy, 0.0);
                    edge_cells[(dx + 1) * 3 + dy + 1] =
                        bodyClearanceCells(reference, neighbor, fine_origin, true);
                }
            }
            // Score only measured obstacles in the existing inflated horizontal slice.
            // The body and swept-edge checks above remain the feasibility criterion.
            const double resolution = map_ptr_->getInfResolution();
            const int reach = static_cast<int>(std::ceil(preference_range / resolution));
            for (int dx = -reach; dx <= reach; ++dx) {
                for (int dy = -reach; dy <= reach; ++dy) {
                    Vec3f offset(dx * resolution, dy * resolution, 0.0);
                    if (offset.squaredNorm() < preference_range * preference_range) {
                        clearance_offsets.push_back(offset);
                    }
                }
            }
            std::sort(clearance_offsets.begin(), clearance_offsets.end(),
                      [](const Vec3f &a, const Vec3f &b) { return a.squaredNorm() < b.squaredNorm(); });
            clearance_cost.assign(cfg_.map_voxel_num.x() * cfg_.map_voxel_num.y(), -1.0f);
        }
        const auto proximityCost = [&](const Vec3i &id) -> double {
            float &cached = clearance_cost[getLocalIndexHash(id) / cfg_.map_voxel_num.z()];
            if (cached < 0.0f) {
                cached = 0.0f;
                Vec3f p;
                globalIndexToPos(id, p);
                p.z() = md_.start_pt.z();
                for (const auto &offset : clearance_offsets) {
                    if (map_ptr_->getInfGridType(p + offset) == OCCUPIED) {
                        cached = static_cast<float>(1.0 - offset.norm() / preference_range);
                        break;
                    }
                }
            }
            return cached;
        };

        GridNodePtr startPtr = grid_node_buffer_[getLocalIndexHash(start_idx)];
        GridNodePtr endPtr = grid_node_buffer_[getLocalIndexHash(end_idx)];
        endPtr->id_g = end_idx;

        struct OpenEntry {
            double score;
            GridNodePtr node;
            bool operator<(const OpenEntry &other) const { return score > other.score; }
        };
        std::priority_queue<OpenEntry> open_set;
        std::priority_queue<GridNodePtr, std::vector<GridNodePtr>, FrontierComparator> frontier_queue;


        GridNodePtr neighborPtr = NULL;
        GridNodePtr current = NULL;

        startPtr->id_g = start_idx;
        startPtr->rounds = rounds_;
        startPtr->distance_score = 0;
        startPtr->distance_to_goal = getHeu(startPtr, endPtr, cfg_.heu_type);
        startPtr->total_score = startPtr->distance_to_goal;
        startPtr->state = GridNode::OPENSET; //put start node in open set
        startPtr->father_ptr = NULL;
        open_set.push({startPtr->total_score, startPtr});
        int num_iter = 0;
        vector<GridNodePtr> node_path;

        if (cfg_.visual_process) {
            ros_ptr_->vizAstarPoints(
                    start_pt,
                    Color::Green(),
                    "start_pt",
                    0.3, 1);
            ros_ptr_->vizAstarPoints(
                    end_pt,
                    Color::Blue(),
                    "goal_pt",
                    0.3, 1);
        }

        while (!open_set.empty()) {
            const auto entry = open_set.top();
            open_set.pop();
            current = entry.node;
            if (current->state == GridNode::CLOSEDSET || entry.score != current->total_score) {
                continue;
            }
            num_iter++;
            if (cfg_.visual_process) {
                rog_map::Vec3f local_pt;
                globalIndexToPos(current->id_g, local_pt);
                ros_ptr_->vizAstarPoints(
                        local_pt,
                        Color(Color::Pink(), 0.5),
                        "astar_process",
                        0.1);
                usleep(1000);
            }
            if (current->id_g(0) == endPtr->id_g(0) &&
                current->id_g(1) == endPtr->id_g(1) &&
                current->id_g(2) == endPtr->id_g(2)) {
                retrievePath(current, node_path);
                if (start_pt_out_local_map) {
                    rog_map::Vec3i start_idx_g;
                    posToGlobalIndex(start_pt, start_idx_g);
                    GridNodePtr temp_ptr(new GridNode);
                    temp_ptr->id_g = start_idx_g;
                    node_path.push_back(temp_ptr);
                }
                ConvertNodePathToPointPath(node_path, out_path);
                return end_pt_out_local_map ? REACH_HORIZON : REACH_GOAL;
            }

            // Distance terminate condition
            if (searching_horizon > 0 && current->distance_score > searching_horizon / md_.resolution) {
                GridNodePtr local_goal = current;
                if (md_.unknown_as_occ && !frontier_queue.empty()) {
                    local_goal = frontier_queue.top()->father_ptr;
                    if (local_goal->distance_to_goal > current->distance_to_goal) {
                        local_goal = current;
                    }
                }
                retrievePath(local_goal, node_path);
                if (start_pt_out_local_map) {
                    node_path.push_back(startPtr);
                }
                ConvertNodePathToPointPath(node_path, out_path);
                return REACH_HORIZON;
            }


            current->state = GridNode::CLOSEDSET; //move current node from open set to closed set.

            for (int dx = -1; dx <= 1; dx++)
                for (int dy = -1; dy <= 1; dy++)
                    for (int dz = md_.horizontal ? 0 : -1; dz <= (md_.horizontal ? 0 : 1); dz++) {
                        if (dx == 0 && dy == 0 && dz == 0) {
                            continue;
                        }
                        if (!cfg_.allow_diag &&
                            (std::abs(dx) + std::abs(dy) + std::abs(dz) > 1)) {
                            continue;
                        }

                        rog_map::Vec3i neighborIdx;
                        rog_map::Vec3f neighborPos;
                        neighborIdx(0) = (current->id_g)(0) + dx;
                        neighborIdx(1) = (current->id_g)(1) + dy;
                        neighborIdx(2) = (current->id_g)(2) + dz;
                        globalIndexToPos(neighborIdx, neighborPos);

                        if (!insideLocalMap(neighborIdx)) {
                            continue;
                        }

                        rog_map::GridType neighbor_type;

                        if (md_.use_inf_map) {
                            neighbor_type = map_ptr_->getInfGridType(neighborPos);
                        } else {
                            if (!md_.use_inf_neighbor) {
                                neighbor_type = map_ptr_->getGridType(neighborPos);
                            } else {
                                // use prob map, but query all neighbors of the current node
                                // if there is one neighbor is occupied, then the neighbor is occupied.
                                neighbor_type = neighborHaveOne(OCCUPIED, neighborIdx) ? OCCUPIED : UNDEFINED;
                                // if there is one known free neighbor, then the neighbor is known free.
                                if (md_.unknown_as_occ && neighbor_type != OCCUPIED) {
                                    neighbor_type = neighborHaveOne(KNOWN_FREE, neighborIdx) ? KNOWN_FREE : UNKNOWN;
                                }
                            }
                        }

                        if (neighbor_type == OCCUPIED || neighbor_type == OUT_OF_MAP) {
                            continue;
                        }

                        if (md_.unknown_as_occ && neighbor_type == UNKNOWN) {
                            continue;
                        }

                        neighborPtr = grid_node_buffer_[getLocalIndexHash(neighborIdx)];
                        if (neighborPtr == nullptr) {
                            cout << rog_map::RED << " -- [RM] neighborPtr is null, which should not happen." <<
                                 rog_map::RESET
                                 << endl;
                            continue;
                        }
                        neighborPtr->id_g = neighborIdx;

                        bool flag_explored = neighborPtr->rounds == rounds_;

                        if (flag_explored && neighborPtr->state == GridNode::CLOSEDSET) {
                            continue; //in closed set.
                        }
                        if (check_body) {
                            const Vec3i neighbor_fine = fine_origin + fine_cells_per_step * (neighborIdx - start_idx);
                            neighborPos.z() = md_.start_pt.z();
                            if (!flag_explored && !bodyCellsClear(node_cells, neighbor_fine, md_.start_pt,
                                                                  neighborPos, neighborPos - md_.start_pt)) {
                                neighborPtr->rounds = rounds_;
                                neighborPtr->state = GridNode::CLOSEDSET;
                                continue;
                            }
                            if (current == startPtr) {
                                if (!isBodyLineFree(md_.start_pt, neighborPos)) {
                                    continue;
                                }
                            } else {
                                const Vec3i current_fine =
                                    fine_origin + fine_cells_per_step * (current->id_g - start_idx);
                                Vec3f current_pos;
                                globalIndexToPos(current->id_g, current_pos);
                                current_pos.z() = md_.start_pt.z();
                                const Vec3f direction = neighborPos - current_pos;
                                // Cached node checks cannot enforce the direction of departure.
                                // Recheck just the shadow cells eligible for an initial exemption.
                                const bool returns_to_shadow = std::any_of(initial_shadows.begin(), initial_shadows.end(),
                                    [&](const Vec3f &center) {
                                        const Vec3f offset = current_pos - center;
                                        const double inward = offset.dot(direction);
                                        if (inward >= -1e-8) {
                                            return false;
                                        }
                                        const double t = std::min(1.0, -inward / direction.squaredNorm());
                                        const double radius = std::max(0.0, robot_body_radius_ - 1e-9);
                                        return (offset + t * direction).squaredNorm() < radius * radius;
                                    });
                                if (returns_to_shadow) {
                                    continue;
                                }
                                if (!bodyCellsClear(edge_cells[(dx + 1) * 3 + dy + 1], current_fine,
                                                    md_.start_pt, current_pos, direction)) {
                                    continue;
                                }
                            }
                        }

                        if (md_.unknown_as_occ && neighbor_type == UNKNOWN && neighborPtr) {
                            // the frontier is recorded but not expand.
                            neighborPtr->father_ptr = current;
                            rog_map::Vec3f pos;
                            globalIndexToPos(neighborIdx, pos);
                            neighborPtr->distance_to_goal = getHeu(neighborPtr, endPtr, cfg_.heu_type);
                            frontier_queue.push(neighborPtr);
                            continue;
                        }

                        neighborPtr->rounds = rounds_;
                        const double step = std::sqrt(dx * dx + dy * dy + dz * dz);
                        const double proximity = check_body
                            ? 0.5 * (proximityCost(current->id_g) + proximityCost(neighborIdx)) : 0.0;
                        // A restart after braking favors the forward side of a post.
                        // Reverse edges stay available when the observed gap requires them.
                        const double retreat = prefer_forward
                            ? std::max(0.0, -Vec3f(dx, dy, dz).dot(forward)) : 0.0;
                        const double heu = getHeu(neighborPtr, endPtr, cfg_.heu_type);
                        const double path_cost = current->total_score - current->distance_to_goal;
                        const double score = path_cost + step * (1.0 + proximity) + 2.0 * retreat + heu;
                        if (!flag_explored || score < neighborPtr->total_score) {
                            neighborPtr->state = GridNode::OPENSET;
                            neighborPtr->father_ptr = current;
                            // The horizon still measures physical travel, regardless of proximity cost.
                            neighborPtr->distance_score = current->distance_score + step;
                            neighborPtr->distance_to_goal = heu;
                            neighborPtr->total_score = score;
                            open_set.push({score, neighborPtr});
                        }
                    }
            double time_2 = ros_ptr_->getSimTime();
            if (!cfg_.visual_process && (time_2 - time_1) > time_out) {
                fmt::print(fg(fmt::color::indian_red),
                           "Failed in A star path searching !!! {} seconds time limit exceeded.\n", time_out);
                return TIME_OUT;
            }
        }
        double time_2 = ros_ptr_->getSimTime();
        if ((time_2 - time_1) > time_out) {
            fmt::print(fg(fmt::color::indian_red), "Time consume in A star path finding is {} s, iter={}.\n",
                       (time_2 - time_1),
                       num_iter);
            return NO_PATH;
        }

        if (md_.unknown_as_occ && !frontier_queue.empty()) {
            GridNodePtr local_goal;
            while (!frontier_queue.empty()) {
                local_goal = frontier_queue.top();
                frontier_queue.pop();
                rog_map::Vec3f pos;
                globalIndexToPos(local_goal->id_g, pos);
                if ((pos - start_pt).norm() < 1.0) {
                    continue;
                }
                break;
            }
            if (frontier_queue.empty()) {
                cout << rog_map::RED << " -- [A*] Frontier queue is empty, return." << rog_map::RESET << endl;
                return NO_PATH;
            }
            retrievePath(local_goal, node_path);
            if (start_pt_out_local_map) {
                node_path.push_back(startPtr);
            }
            ConvertNodePathToPointPath(node_path, out_path);
            cout << rog_map::BLUE << "Frontier queue: " << frontier_queue.size() << endl;
            return REACH_HORIZON;
        }
        ros_ptr_->error(" -- [A*] Point to point path cannot find path with iter num: {}, return.", num_iter);
        return NO_PATH;
    }

    RET_CODE Astar::escapePathSearch(const rog_map::Vec3f &start_pt, const int flag, rog_map::vec_Vec3f &out_path) {
        RET_CODE setup_ret = setup(start_pt, start_pt, flag, 999);
        if (setup_ret != SUCCESS) {
            return setup_ret;
        }

        double time_1 = ros_ptr_->getSimTime();
        ++rounds_;

        posToGlobalIndex(md_.local_map_center_d, md_.local_map_center_id_g);
        /// 2) Check start point

        if (!insideLocalMap(start_pt) ||
            !map_ptr_->insideLocalMap(start_pt)) {
            fmt::print(fg(fmt::color::indian_red), " -- [A*] {}: escape start point is not inside local map.\n",
                       RET_CODE_STR[INIT_ERROR].c_str());
            return INIT_ERROR;
        }
        rog_map::Vec3f local_start_pt = start_pt;
//        rog_map::GridType start_type = map_ptr_->getGridType(local_start_pt);
        if (!map_ptr_->getNearestCellNot(OCCUPIED, start_pt, local_start_pt,3.0)) {
            cout << rog_map::RED <<
                 " -- [A*] " << RET_CODE_STR[INIT_ERROR]
                 << " : escape start point deeply occupied, cannot find feasible path.\n" << rog_map::RESET << endl;
            return INIT_ERROR;
        }

        if (md_.horizontal) {
            local_start_pt.z() = start_pt.z();
        }
        rog_map::Vec3i start_idx;
        posToGlobalIndex(local_start_pt, start_idx);

        GridNodePtr startPtr = grid_node_buffer_[getLocalIndexHash(start_idx)];
        std::priority_queue<GridNodePtr, std::vector<GridNodePtr>, NodeComparator> open_set;
        GridNodePtr neighborPtr = NULL;
        GridNodePtr current = NULL;

        startPtr->id_g = start_idx;
        startPtr->rounds = rounds_;
        startPtr->distance_score = 0;
        startPtr->total_score = 0;
        startPtr->state = GridNode::OPENSET; //put start node in open set
        startPtr->father_ptr = NULL;
        open_set.push(startPtr); //put start in open set
        int num_iter = 0;

        vector<GridNodePtr> node_path;

        if (cfg_.visual_process) {
            ros_ptr_->vizAstarPoints(local_start_pt, Color::Orange(), "local_start_pt",
                                     0.05,
                                     1);
        }
        while (!open_set.empty()) {
            num_iter++;
            current = open_set.top();
            open_set.pop();
            if (cfg_.visual_process) {
                rog_map::Vec3f local_pt;
                globalIndexToPos(current->id_g, local_pt);
                ros_ptr_->vizAstarPoints(local_pt,
                                         Color::Pink(),
                                         "astar_process",
                                         0.05);
                usleep(1000);
            }
            rog_map::Vec3f cur_pos;
            globalIndexToPos(current->id_g, cur_pos);
            rog_map::GridType cur_inf_type = map_ptr_->getInfGridType(cur_pos);
            if (md_.unknown_as_occ && cur_inf_type != OCCUPIED && cur_inf_type != UNKNOWN) {
                retrievePath(current, node_path);
                ConvertNodePathToPointPath(node_path, out_path);
//                double time_2 = ros_ptr_->getSimTime();
                //                    printf("\033[34m Escape: A star iter:%d, time:%.3f ms\033[0m\n", num_iter, (time_2 - time_1).toSec() * 1000);
                return REACH_HORIZON;
            }

            if (md_.unknown_as_free && cur_inf_type != OCCUPIED) {
                retrievePath(current, node_path);
                ConvertNodePathToPointPath(node_path, out_path);
//                double time_2 = ros_ptr_->getSimTime();
                //                    printf("\033[34m Escape: A star iter:%d, time:%.3f ms\033[0m\n", num_iter, (time_2 - time_1).toSec() * 1000);
                return REACH_HORIZON;
            }

            current->state = GridNode::CLOSEDSET; //move current node from open set to closed set.

            for (int dx = -1; dx <= 1; dx++)
                for (int dy = -1; dy <= 1; dy++)
                    for (int dz = md_.horizontal ? 0 : -1; dz <= (md_.horizontal ? 0 : 1); dz++) {
                        if (dx == 0 && dy == 0 && dz == 0) {
                            continue;
                        }
                        rog_map::Vec3i neighborIdx;
                        rog_map::Vec3f neighborPos;
                        neighborIdx(0) = (current->id_g)(0) + dx;
                        neighborIdx(1) = (current->id_g)(1) + dy;
                        neighborIdx(2) = (current->id_g)(2) + dz;
                        globalIndexToPos(neighborIdx, neighborPos);
                        if (!map_ptr_->insideLocalMap(neighborPos) ||
                            !insideLocalMap(neighborIdx)) {
                            continue;
                        }

                        rog_map::GridType neighbor_type;
                        if (md_.use_inf_map) {
                            neighbor_type = map_ptr_->getInfGridType(neighborPos);
                        } else {
                            neighbor_type = map_ptr_->getGridType(neighborPos);
                        }

                        if (neighbor_type == OCCUPIED || neighbor_type == OUT_OF_MAP) {
                            continue;
                        }

                        if (md_.unknown_as_occ && neighbor_type == UNKNOWN) {
                            continue;
                        }

                        neighborPtr = grid_node_buffer_[getLocalIndexHash(neighborIdx)];
                        if (neighborPtr == nullptr) {
                            cout << rog_map::RED << " -- [RM] neighborPtr is null, which should not happen" <<
                                 rog_map::RESET << endl;
                            continue;
                        }
                        neighborPtr->id_g = neighborIdx;

                        bool flag_explored = neighborPtr->rounds == rounds_;

                        if (flag_explored && neighborPtr->state == GridNode::CLOSEDSET) {
                            continue; //in closed set.
                        }

                        neighborPtr->rounds = rounds_;
                        double distance_score = sqrt(dx * dx + dy * dy + dz * dz);
                        distance_score = current->distance_score + distance_score;
                        rog_map::Vec3f pos;
                        globalIndexToPos(neighborIdx, pos);
                        double heu_score = 0;
                        if (!flag_explored) {
                            //discover a new node
                            neighborPtr->state = GridNode::OPENSET;
                            neighborPtr->father_ptr = current;
                            neighborPtr->distance_score = distance_score;
                            neighborPtr->total_score = distance_score + heu_score;
                            open_set.push(neighborPtr); //put neighbor in open set and record it.
                        } else if (distance_score < neighborPtr->distance_score) {
                            neighborPtr->father_ptr = current;
                            neighborPtr->distance_score = distance_score;
                            neighborPtr->total_score = distance_score + heu_score;
                        }
                    }
            double time_2 = ros_ptr_->getSimTime();
            if (!cfg_.visual_process && (time_2 - time_1) > 0.2) {
                fmt::print(fg(fmt::color::indian_red),
                           "Failed in A star path searching !!! 0.2 seconds time limit exceeded.\n");
                return TIME_OUT;
            }
        }
        double time_2 = ros_ptr_->getSimTime();
        if ((time_2 - time_1) > 0.1) {
            fmt::print(fg(fmt::color::indian_red), "Time consume in A star path finding is {} s, iter={}.\n",
                       (time_2 - time_1),
                       num_iter);
        }
        cout << rog_map::RED << " -- [A*] Escape path searcher, cannot find path, return." << rog_map::RESET << endl;
        return NO_PATH;
    }

    bool Astar::neighborHaveOne(const rog_map::GridType& type, const rog_map::Vec3i& src_id) {
        for (const auto& nei : neighbor_list) {
            rog_map::Vec3i nei_id = src_id + nei;
            if (!insideLocalMap(nei_id)) {
                continue;
            }
            rog_map::Vec3f nei_pos;
            globalIndexToPos(nei_id, nei_pos);
            rog_map::GridType nei_type;
            if (md_.use_inf_map) {
                nei_type = map_ptr_->getInfGridType(nei_pos);
            }
            else {
                nei_type = map_ptr_->getGridType(nei_pos);
            }
            if (nei_type == type) {
                return true;
            }
        }
        return false;
    }
}
