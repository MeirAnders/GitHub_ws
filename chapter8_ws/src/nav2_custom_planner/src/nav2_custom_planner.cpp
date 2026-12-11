#include "nav2_util/node_utils.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include "nav2_core/exceptions.hpp"
#include "nav2_custom_planner/nav2_custom_planner.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "tf2/LinearMath/Quaternion.h"

namespace nav2_custom_planner {

namespace {

struct Node {
    double f;
    double g;
    int idx;
    bool operator>(const Node &other) const {
        return f > other.f;
    }
};

double octile(int x1, int y1, int x2, int y2) {
    int dx = std::abs(x1 - x2);
    int dy = std::abs(y1 - y2);
    return std::max(dx, dy) + (std::sqrt(2.0) - 1.0) * std::min(dx, dy);
}

} // namespace

// 栅格可通行判断：越界/致命障碍/内切膨胀区不可通行，未知区由 allow_unknown 决定
bool CustomPlanner::isTraversable(
    unsigned int mx, unsigned int my, bool allow_unknown) const {
    if (mx >= costmap_->getSizeInCellsX() || my >= costmap_->getSizeInCellsY()) {
        return false;
    }
    const unsigned char c = costmap_->getCost(mx, my);
    if (c == nav2_costmap_2d::NO_INFORMATION) {
        return allow_unknown;
    }
    return c < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
}

// Amanatides-Woo 体素遍历：防切角穿缝，且不穿过高膨胀区
bool CustomPlanner::lineOfSight(
    int x0, int y0, int x1, int y1, bool allow_unknown) const {
    auto safe_cell = [&](int x, int y){
        if (x < 0 || y < 0) return false;    
        unsigned int ux = static_cast<unsigned int>(x);
        unsigned int uy = static_cast<unsigned int>(y);
        if (!isTraversable(ux, uy, allow_unknown)) return false;
        // 拉直时避免穿过贴近障碍的高代价膨胀带
        unsigned char c = costmap_ -> getCost(ux, uy);
        return (c == nav2_costmap_2d::NO_INFORMATION) || (c < 128);
    };


    int x = x0, y = y0;
    int dx = x1 - x0, dy = y1 - y0;
    if (dx == 0 && dy == 0) return safe_cell(x, y);

    int sx = (dx > 0) ? 1 : (dx < 0 ? -1 : 0);
    int sy = (dy > 0) ? 1 : (dy < 0 ? -1 : 0);
    int adx = std::abs(dx), ady = std::abs(dy);
    const double INF = std::numeric_limits<double>::infinity();
    double t_dx = adx ? 1.0 / adx : INF;
    double t_dy = ady ? 1.0 / ady : INF;
    double t_mx = adx ? 0.5 / adx : INF;
    double t_my = ady ? 0.5 / ady : INF;

    while (x != x1 || y != y1) {
        if (t_mx < t_my - 1e-12) {
            x += sx; t_mx += t_dx;
        } else if (t_my < t_mx - 1e-12) {
            y += sy; t_my += t_dy;
        } else {
            // 恰好过角点：两侧正交格必须都安全
            if (!safe_cell(x + sx, y) || !safe_cell(x, y + sy)) return false;
            x += sx; y += sy;
            t_mx += t_dx; t_my += t_dy;
        }
        if (!safe_cell(x, y)) return false;
    }
    return true;
    
}

CustomPlanner::TuningParams CustomPlanner::getTuningParams() const {
    std::lock_guard<std::mutex> lock(tuning_mutex_);
    return tuning_;
}

void CustomPlanner::configure(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent, std::string name,
        std::shared_ptr<tf2_ros::Buffer> tf,
        std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) {
    tf_ = tf;
    node_ = parent.lock();
    name_ = name;
    costmap_ = costmap_ros->getCostmap();
    global_frame_ = costmap_ros->getGlobalFrameID();

    // ---- 参数声明（与 nav2_params.yaml 中 GridBased.* 一一对应）----
    nav2_util::declare_parameter_if_not_declared(
        node_, name_ + ".interpolation_resolution", rclcpp::ParameterValue(0.05));
    nav2_util::declare_parameter_if_not_declared(
        node_, name_ + ".heuristic_weight", rclcpp::ParameterValue(1.0));
    nav2_util::declare_parameter_if_not_declared(
        node_, name_ + ".cost_weight", rclcpp::ParameterValue(2.0));
    nav2_util::declare_parameter_if_not_declared(
        node_, name_ + ".allow_unknown", rclcpp::ParameterValue(true));
    nav2_util::declare_parameter_if_not_declared(
        node_, name_ + ".use_los_shortcut", rclcpp::ParameterValue(true));
    nav2_util::declare_parameter_if_not_declared(
        node_, name_ + ".max_iterations", rclcpp::ParameterValue(500000));

    {
        std::lock_guard<std::mutex> lock(tuning_mutex_);
        node_->get_parameter(
            name_ + ".interpolation_resolution", tuning_.interpolation_resolution);
        node_->get_parameter(name_ + ".heuristic_weight", tuning_.heuristic_weight);
        node_->get_parameter(name_ + ".cost_weight", tuning_.cost_weight);
        node_->get_parameter(name_ + ".allow_unknown", tuning_.allow_unknown);
        node_->get_parameter(name_ + ".use_los_shortcut", tuning_.use_los_shortcut);
        node_->get_parameter(name_ + ".max_iterations", tuning_.max_iterations);
    }

    // ---- 运行期参数回调：ros2 param set / 面板改参后立即生效 ----
    // 说明：Nav2 的 planner_server 默认单线程 spin，这里仍加锁，
    // 保证在 MultiThreadedExecutor / 组合式启动下不会读到半更新状态。
    on_set_params_cb_ = node_->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> & parameters) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            std::lock_guard<std::mutex> lock(tuning_mutex_);
            for (const auto & p : parameters) {
                const std::string & n = p.get_name();
                try {
                    bool changed = false;
                    if (n == name_ + ".interpolation_resolution") {
                        tuning_.interpolation_resolution = std::max(0.01, p.as_double());
                        changed = true;
                    } else if (n == name_ + ".heuristic_weight") {
                        tuning_.heuristic_weight = std::max(0.0, p.as_double());
                        changed = true;
                    } else if (n == name_ + ".cost_weight") {
                        tuning_.cost_weight = std::max(0.0, p.as_double());
                        changed = true;
                    } else if (n == name_ + ".allow_unknown") {
                        tuning_.allow_unknown = p.as_bool();
                        changed = true;
                    } else if (n == name_ + ".use_los_shortcut") {
                        tuning_.use_los_shortcut = p.as_bool();
                        changed = true;
                    } else if (n == name_ + ".max_iterations") {
                        tuning_.max_iterations = std::max<std::int64_t>(1, p.as_int());
                        changed = true;
                    }
                    if (changed) {
                        RCLCPP_INFO(node_->get_logger(),
                                    "[CustomPlanner] 参数 %s 已更新为 %s",
                                    n.c_str(), p.value_to_string().c_str());
                    }
                } catch (const std::exception & e) {
                    result.successful = false;
                    result.reason = std::string("参数类型不匹配: ") + e.what();
                    return result;
                }
            }
            return result;
        });

    RCLCPP_INFO(node_->get_logger(),
                "[CustomPlanner] 配置完成：resolution=%.3f heuristic=%.2f cost=%.2f "
                "unknown=%s los=%s max_iter=%d",
                tuning_.interpolation_resolution, tuning_.heuristic_weight,
                tuning_.cost_weight, tuning_.allow_unknown ? "true" : "false",
                tuning_.use_los_shortcut ? "true" : "false", tuning_.max_iterations);
}

void CustomPlanner::cleanup() {
    on_set_params_cb_.reset();
    RCLCPP_INFO(node_->get_logger(), "正在清理类型为 CustomPlanner 的插件 %s",
                name_.c_str());
}

void CustomPlanner::activate() {
    RCLCPP_INFO(node_->get_logger(), "正在激活类型为 CustomPlanner 的插件 %s",
                name_.c_str());
}

void CustomPlanner::deactivate() {
    RCLCPP_INFO(node_->get_logger(), "正在停用类型为 CustomPlanner 的插件 %s",
                name_.c_str());
}

nav_msgs::msg::Path
CustomPlanner::createPlan(const geometry_msgs::msg::PoseStamped &start,
                          const geometry_msgs::msg::PoseStamped &goal) {
    // 0. 拷贝一份参数快照：规划过程中即使面板改参，本次规划也保持一致
    const TuningParams params = getTuningParams();

    // 1. 声明并初始化 global_path
    nav_msgs::msg::Path global_path;
    global_path.poses.clear();
    global_path.header.stamp = node_->now();
    global_path.header.frame_id = global_frame_;

    // 2. 检查起点和目标是否在全局坐标系中
    if (start.header.frame_id != global_frame_) {
        RCLCPP_ERROR(node_->get_logger(), "规划器仅接受来自 %s 坐标系的起始位置",
                     global_frame_.c_str());
        return global_path;
    }
    if (goal.header.frame_id != global_frame_) {
        RCLCPP_ERROR(node_->get_logger(), "规划器仅接受来自 %s 坐标系的目标位置",
                     global_frame_.c_str());
        return global_path;
    }

    // 3. 给代价地图加锁，并把起终点世界坐标转为栅格坐标
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));

    unsigned int sx, sy, gx, gy;
    if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, sx, sy)) {
        throw nav2_core::PlannerException("起点超出全局代价地图范围");
    }
    if (!costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, gx, gy)) {
        throw nav2_core::PlannerException("目标点超出全局代价地图范围");
    }
    if (!isTraversable(gx, gy, params.allow_unknown)) {
        throw nav2_core::PlannerException("目标点位于障碍物或膨胀区内，无法规划");
    }

    const int size_x = static_cast<int>(costmap_->getSizeInCellsX());
    const int size_y = static_cast<int>(costmap_->getSizeInCellsY());
    const int total_cells = size_x * size_y;
    const int start_idx = static_cast<int>(sy) * size_x + static_cast<int>(sx);
    const int goal_idx = static_cast<int>(gy) * size_x + static_cast<int>(gx);

    // 4. 代价感知 8 邻域加权 A* 搜索
    const double INF = std::numeric_limits<double>::infinity();
    std::vector<double> g_score(total_cells, INF);
    std::vector<int> parent(total_cells, -1);
    std::vector<uint8_t> closed(total_cells, 0);
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;

    g_score[start_idx] = 0.0;
    pq.push(Node{params.heuristic_weight * octile(sx, sy, gx, gy), 0.0, start_idx});

    static constexpr int kDirs[8][2] = {
        {1, 0}, {-1, 0}, {0, 1}, {0, -1},
        {1, 1}, {1, -1}, {-1, 1}, {-1, -1}
    };
    const double kSqrt2 = std::sqrt(2.0);

    bool found = false;
    int iterations = 0;

    while (!pq.empty() && iterations < params.max_iterations) {
        Node cur = pq.top();
        pq.pop();

        if (closed[cur.idx]) {
            continue;
        }
        closed[cur.idx] = 1;
        ++iterations;

        if (cur.idx == goal_idx) {
            found = true;
            break;
        }

        const int cx = cur.idx % size_x;
        const int cy = cur.idx / size_x;

        for (int i = 0; i < 8; ++i) {
            const int dx = kDirs[i][0];
            const int dy = kDirs[i][1];
            const int nx = cx + dx;
            const int ny = cy + dy;

            if (nx < 0 || ny < 0 || nx >= size_x || ny >= size_y) {
                continue;
            }
            if (!isTraversable(static_cast<unsigned int>(nx),
                               static_cast<unsigned int>(ny), params.allow_unknown)) {
                continue;
            }
            // 对角移动禁止“贴角穿越”：两个正交邻居必须都可通行
            if (dx != 0 && dy != 0) {
                if (!isTraversable(static_cast<unsigned int>(cx + dx),
                                   static_cast<unsigned int>(cy), params.allow_unknown) ||
                    !isTraversable(static_cast<unsigned int>(cx),
                                   static_cast<unsigned int>(cy + dy), params.allow_unknown)) {
                    continue;
                }
            }

            const int nidx = ny * size_x + nx;
            if (closed[nidx]) {
                continue;
            }

            unsigned char c = costmap_->getCost(static_cast<unsigned int>(nx),
                                                static_cast<unsigned int>(ny));
            double cell_cost = (c == nav2_costmap_2d::NO_INFORMATION)
                                   ? 0.0
                                   : static_cast<double>(c) / 252.0;
            double base_step = (dx != 0 && dy != 0) ? kSqrt2 : 1.0;
            double ng = cur.g + base_step * (1.0 + params.cost_weight * cell_cost);

            if (ng + 1e-12 < g_score[nidx]) {
                g_score[nidx] = ng;
                parent[nidx] = cur.idx;
                double nf = ng + params.heuristic_weight * octile(nx, ny, gx, gy);
                pq.push(Node{nf, ng, nidx});
            }
        }
    }

    if (!found) {
        throw nav2_core::PlannerException("A* 搜索未找到可行路径");
    }

    // 5. 回溯栅格路径
    std::vector<std::pair<int, int>> grid_path;
    for (int cur = goal_idx; cur != -1; cur = parent[cur]) {
        grid_path.emplace_back(cur % size_x, cur / size_x);
        if (cur == start_idx) {
            break;
        }
    }
    std::reverse(grid_path.begin(), grid_path.end());

    // 6. 可选：用 Amanatides-Woo 视线检查拉直折线（Theta* 思路）
    if (params.use_los_shortcut && grid_path.size() > 2) {
        std::vector<std::pair<int, int>> simplified;
        simplified.push_back(grid_path.front());
        size_t i = 0;
        while (i + 1 < grid_path.size()) {
            size_t farthest = i + 1;
            for (size_t j = grid_path.size() - 1; j > i + 1; --j) {
                if (lineOfSight(grid_path[i].first, grid_path[i].second,
                                grid_path[j].first, grid_path[j].second,
                                params.allow_unknown)) {
                    farthest = j;
                    break;
                }
            }
            simplified.push_back(grid_path[farthest]);
            i = farthest;
        }
        grid_path = std::move(simplified);
    }

    // 7. 转世界坐标 + 按 interpolation_resolution 插值 + 填充切线航向角
    const double step_res = std::max(params.interpolation_resolution, 0.01);
    auto stamp = node_->now();

    for (size_t i = 0; i + 1 < grid_path.size(); ++i) {
        double wx0, wy0, wx1, wy1;
        costmap_->mapToWorld(grid_path[i].first, grid_path[i].second, wx0, wy0);
        costmap_->mapToWorld(grid_path[i + 1].first, grid_path[i + 1].second, wx1, wy1);

        double dist = std::hypot(wx1 - wx0, wy1 - wy0);
        int steps = std::max(1, static_cast<int>(std::ceil(dist / step_res)));
        double yaw = std::atan2(wy1 - wy0, wx1 - wx0);

        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, yaw);

        for (int s = 0; s < steps; ++s) {
            double ratio = static_cast<double>(s) / static_cast<double>(steps);
            geometry_msgs::msg::PoseStamped pose;
            pose.header.stamp = stamp;
            pose.header.frame_id = global_frame_;
            pose.pose.position.x = wx0 + (wx1 - wx0) * ratio;
            pose.pose.position.y = wy0 + (wy1 - wy0) * ratio;
            pose.pose.position.z = 0.0;
            pose.pose.orientation.x = q.x();
            pose.pose.orientation.y = q.y();
            pose.pose.orientation.z = q.z();
            pose.pose.orientation.w = q.w();
            global_path.poses.push_back(pose);
        }
    }

    // 收尾：加入精确目标位姿
    geometry_msgs::msg::PoseStamped goal_pose = goal;
    goal_pose.header.stamp = stamp;
    goal_pose.header.frame_id = global_frame_;
    global_path.poses.push_back(goal_pose);

    RCLCPP_INFO(node_->get_logger(), "CustomPlanner 规划成功：扩展 %d 节点，输出 %zu 个路径点",
                iterations, global_path.poses.size());
    return global_path;
}
}

 // namespace nav2_custom_planner

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_custom_planner::CustomPlanner,
                        nav2_core::GlobalPlanner)