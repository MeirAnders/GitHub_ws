#ifndef NAV2_CUSTOM_PLANNER__NAV2_CUSTOM_PLANNER_HPP_
#define NAV2_CUSTOM_PLANNER__NAV2_CUSTOM_PLANNER_HPP_
#include <memory>
#include <string>
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_util/robot_utils.hpp"
#include "nav_msgs/msg/path.hpp"

namespace nav2_custom_planner {
// 自定义导航规划器类
class CustomPlanner : public nav2_core::GlobalPlanner {
    public:
        CustomPlanner() = default;
        ~CustomPlanner() = default;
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
        // 坐标变换缓存指针，可用于查询坐标关系
        std::shared_ptr<tf2_ros::Buffer> tf_;
        // 节点指针
        nav2_util::LifecycleNode::SharedPtr node_;
        // 全局代价地图
        nav2_costmap_2d::Costmap2D *costmap_;
        // 全局代价地图的坐标系
        std::string global_frame_, name_;
        // 插值分辨率
        double interpolation_resolution_;
        double heuristic_weight_{1.0};    // 0.0=Dijkstra, 1.0=标准 A*, >1.0=加权 A*
        double cost_weight_{2.0};   // 膨胀层代价权重（越大越远离障碍物）
        bool allow_unknown_{true};   // 是否允许穿过 255 未知区
        bool use_los_shortcut_{true};   // 是否启用 Amanatides-Woo 视线拉直（Theta* 思路）
        int max_iterations_{500000};    // 最大扩展次数，防止极端死循环
    
        // 私有辅助方法：
        bool isTraversable(unsigned int mx, unsigned int my) const;
        bool lineOfSight(int x0, int y0, int x1, int y1) const;
    };    

} // namespace nav2_custom_planner

#endif // NAV2_CUSTOM_PLANNER__NAV2_CUSTOM_PLANNER_HPP_