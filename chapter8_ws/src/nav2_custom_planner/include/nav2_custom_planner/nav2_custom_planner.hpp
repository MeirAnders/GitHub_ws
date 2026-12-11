#ifndef NAV2_CUSTOM_PLANNER__NAV2_CUSTOM_PLANNER_HPP_
#define NAV2_CUSTOM_PLANNER__NAV2_CUSTOM_PLANNER_HPP_

#include <memory>
#include <mutex>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

namespace nav2_custom_planner {

// 自定义导航规划器类
class CustomPlanner : public nav2_core::GlobalPlanner {
    public:
        CustomPlanner() = default;
        ~CustomPlanner() override = default;
        // 插件配置方法
        void configure(
            const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent, std::string name,
            std::shared_ptr<tf2_ros::Buffer> tf,
            std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
        // 插件清理方法
        void cleanup() override;
        // 插件激活方法
        void activate() override;
        // 插件停用方法
        void deactivate() override;
        // 为给定的起始和目标位姿创建路径的方法
        nav_msgs::msg::Path
        createPlan(const geometry_msgs::msg::PoseStamped &start,
                const geometry_msgs::msg::PoseStamped &goal) override;

    private:
        // 规划器可调参数（运行期由参数回调原地更新，无需重启 Nav2）
        struct TuningParams {
            double interpolation_resolution{0.05};  // 路径点插值间距（m）
            double heuristic_weight{1.0};           // 0.0=Dijkstra, 1.0=标准 A*, >1.0=加权 A*
            double cost_weight{2.0};                // 膨胀层代价权重（越大越远离障碍物）
            bool allow_unknown{true};               // 是否允许穿过 255 未知区
            bool use_los_shortcut{true};            // Amanatides-Woo 视线拉直（Theta* 思路）
            int max_iterations{500000};             // 最大扩展次数，防止极端死循环
        };

        // 线程安全地拷贝一份当前参数，createPlan 全程使用快照
        TuningParams getTuningParams() const;

        // 坐标变换缓存指针，可用于查询坐标关系
        std::shared_ptr<tf2_ros::Buffer> tf_;
        // 节点指针
        nav2_util::LifecycleNode::SharedPtr node_;
        // 全局代价地图
        nav2_costmap_2d::Costmap2D * costmap_{nullptr};
        // 全局代价地图的坐标系
        std::string global_frame_, name_;

        mutable std::mutex tuning_mutex_;
        TuningParams tuning_;
        // 运行期参数更新回调句柄
        rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
            on_set_params_cb_;

        // 私有辅助方法：
        bool isTraversable(unsigned int mx, unsigned int my, bool allow_unknown) const;
        bool lineOfSight(
            int x0, int y0, int x1, int y1, bool allow_unknown) const;
    };

} // namespace nav2_custom_planner

#endif // NAV2_CUSTOM_PLANNER__NAV2_CUSTOM_PLANNER_HPP_
