#ifndef NAV2_CUSTOM_PLANNER_ASTAR_PLANNER_HPP_
#define NAV2_CUSTOM_PLANNER_ASTAR_PLANNER_HPP_

#include "string"
#include "memory"
#include "vector" // 用于使用动态数组
#include "queue"  // 用于使用优先数列

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_util/robot_utils.hpp"          // Nav2 提供的通用工具箱，如坐标系转换工具
#include "nav2_util/lifecycle_node.hpp"       // ROS2 生命周期节点控制，如控制插件的激活、休眠等状态
#include "nav2_costmap_2d/costmap_2d_ros.hpp" // 2D 代价地图的核心库，用来获取地图上的障碍物信息

namespace nav2_custom_planner
{
    // 栅格地图上的每一个小格子都变成一个节点
    struct AStarNode
    {
        unsigned int x, y;                 // 节点在代价地图上的横纵栅格坐标
        double g;                          // 实际代价
        double h;                          // 启发代价
        double f;                          // 总代价
        std::shared_ptr<AStarNode> parent; // 记录这个格子是从哪个格子走过来的

        // 构造函数初始化列表（普通的函数定义 : 直接赋值）
        AStarNode(unsigned int x, unsigned int y, double g = 0.0, double h = 0.0, std::shared_ptr<AStarNode> parent = nullptr)
            : x(x), y(y), g(g), h(h), f(g + h), parent(parent) {}
    };

    // 告诉优先队列如何对节点进行排序，将函数包装成系统，成为优先队列的规则
    struct CompareF
    {
        // 重载括号运算符
        bool operator()(const std::shared_ptr<AStarNode> &a, const std::shared_ptr<AStarNode> &b) const
        {
            // 返回 f 值更大的那一个，从而使优先队列变成“最小堆”
            return a->f > b->f;
        }
    };

    class AStarPlanner : public nav2_core::GlobalPlanner
    {
    public:
        AStarPlanner() = default;
        ~AStarPlanner() = default;

        void configure(
            const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
            std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
            std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
        void cleanup() override;
        void activate() override;
        void deactivate() override;
        nav_msgs::msg::Path createPlan(
            const geometry_msgs::msg::PoseStamped &start,
            const geometry_msgs::msg::PoseStamped &goal) override;

    protected:
        // 计算两个栅格坐标之间的启发代价
        double calculateHeuristic(unsigned int x1, unsigned int y1, unsigned int x2, unsigned int y2);
        // 检查代价地图上这个位置是不是障碍物
        bool isCollisionFree(unsigned int x, unsigned int y);

        // 坐标变换缓存指针，可用于查询坐标关系
        std::shared_ptr<tf2_ros::Buffer> tf_;
        // 节点指针
        nav2_util::LifecycleNode::SharedPtr node_;
        // 全局代价地图
        nav2_costmap_2d::Costmap2D *costmap_;
        // 全局坐标系的名字
        std::string global_frame_;
        // 插件的名字
        std::string name_;

        // 从 yaml 配置文件里读取的专属参数：是否允许路径规划穿过未知区域
        bool allow_unknown_;
    };

}

#endif