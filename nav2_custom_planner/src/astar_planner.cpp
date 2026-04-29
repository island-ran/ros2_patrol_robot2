#include "nav2_custom_planner/astar_planner.hpp"
#include "nav2_util/node_utils.hpp"
#include <cmath>
#include "algorithm"
#include "nav2_core/exceptions.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace nav2_custom_planner
{
    void AStarPlanner::configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
                    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
                    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
    {
        tf_ = tf;
        node_ = parent.lock();
        name_ = name;   // 插件的名字
        costmap_ = costmap_ros->getCostmap();   // 代价地图
        global_frame_ = costmap_ros->getGlobalFrameID();    // 全局坐标系的 Frame id

        // 参数初始化
        nav2_util::declare_parameter_if_not_declared(node_, name_ + ".allow_unknown_", rclcpp::ParameterValue(false));
        node_->get_parameter(name_ + ".allow_unknown_",allow_unknown_);

        RCLCPP_INFO(node_->get_logger(), "A* 规划器[%s]已配置完成！",name_.c_str());
    }

    void AStarPlanner::cleanup()
    {
        RCLCPP_INFO(node_->get_logger(), "正在清理类型为 AStarPlanner 的插件 %s",name_.c_str());
    }

    void AStarPlanner::activate()
    {
        RCLCPP_INFO(node_->get_logger(), "正在激活类型为 AStarPlanner 的插件 %s",name_.c_str());
    }

    void AStarPlanner::deactivate()
    {
        RCLCPP_INFO(node_->get_logger(), "正在停用类型为 AStarPlanner 的插件 %s",name_.c_str());
    }

    double AStarPlanner::calculateHeuristic(unsigned int x1, unsigned int y1, unsigned int x2, unsigned int y2)
    {
        // 用于计算直角三角形的斜边长度，即两点间的直线距离
        return std::hypot(static_cast<double>(x2-x1), static_cast<double>(y2-y1));
    }

    bool AStarPlanner::isCollisionFree(unsigned int x, unsigned int y)
    {
        unsigned char cost = costmap_->getCost(x,y);

        // 无障碍
        if(cost == nav2_costmap_2d::FREE_SPACE)
        {
            return true;
        }
        // 致命障碍
        if(cost == nav2_costmap_2d::LETHAL_OBSTACLE||cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
        {
            return false;
        }
        // 未知区域
        if(cost == nav2_costmap_2d::NO_INFORMATION)
        {
            return allow_unknown_;
        }
        // 其他代价
        return true;
    }

    nav_msgs::msg::Path AStarPlanner::createPlan(const geometry_msgs::msg::PoseStamped &start, const geometry_msgs::msg::PoseStamped &goal)
    {
        // 一、初始化
        // 1.声明并初始化 global_path
        nav_msgs::msg::Path global_path;
        global_path.poses.clear();
        global_path.header.stamp = node_->now();
        global_path.header.frame_id = global_frame_;

        // 2.检查目标和起始状态是否在全局坐标系中
        if (start.header.frame_id != global_frame_)
        {
            RCLCPP_ERROR(node_->get_logger(), "规划器仅接受来自 %s 坐标系的起始位置",global_frame_.c_str());
            return global_path;
        }

        if (goal.header.frame_id != global_frame_)
        {
            RCLCPP_INFO(node_->get_logger(), "规划器仅接受来自 %s 坐标系的目标位置",global_frame_.c_str());
            return global_path;
        }

        // 3.将物理坐标系转换为代价地图
        unsigned int start_x, start_y, goal_x, goal_y;
        if(!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, start_x,start_y)||!costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, goal_x,goal_y))
        {
            throw nav2_core::PlannerException("起点或者终点超出了地图边界！");
        }

        // 二、准备 A*
        // 1.Openlist:待探索名单（装什么，装在哪儿，按什么规则排队）
        std::priority_queue<std::shared_ptr<AStarNode>,std::vector<std::shared_ptr<AStarNode>>,CompareF> open_list;
        
        // 2.Closedlist：已探索名单
        unsigned int size_x = costmap_->getSizeInCellsX();
        unsigned int size_y = costmap_->getSizeInCellsY();
        // 二维数组的创建（x列，y行，全填false）
        std::vector<std::vector<bool>> closed_list(size_x,std::vector<bool>(size_y,false));

        // 3.定义机器人可走的8个方向
        std::vector<std::pair<int,int>> directions = {{0,1}, {0,-1}, {1,0}, {-1,0}, {1,1}, {1,-1}, {-1,1}, {-1,-1}};

        // 4.创建起点（x,y,g,h,parent）
        auto start_node = std::make_shared<AStarNode>(start_x, start_y, 0.0, calculateHeuristic(start_x, start_y, goal_x, goal_y));
        open_list.push(start_node);

        // 三、
        while(!open_list.empty())
        {
            // 1.拿出代价f最小的格子
            auto current = open_list.top();
            open_list.pop();
            // 如果探索过，则跳过
            if (closed_list[current->x][current->y])
            {
                continue;
            }

            // 2.否则标记当前格子为“已探索”
            closed_list[current->x][current->y] = true;

            // 3.抵达终点,开始回溯路线
            if(current->x == goal_x && current->y == goal_y)
            {
                auto node_ptr = current;
                while(node_ptr != nullptr)
                {
                    // 将栅格坐标换算成物理坐标
                    double world_x, world_y;
                    costmap_->mapToWorld(node_ptr->x, node_ptr->y, world_x, world_y);

                    geometry_msgs::msg::PoseStamped pose;
                    pose.header.stamp = node_->now();
                    pose.header.frame_id = global_frame_;
                    pose.pose.position.x = world_x;
                    pose.pose.position.y = world_y;
                    pose.pose.position.z = 0.0;
                    
                    global_path.poses.push_back(pose);
                    // 往上找父节点
                    node_ptr = node_ptr->parent;
                }
                // 将路径反转
                std::reverse(global_path.poses.begin(),global_path.poses.end());
                return global_path;
            }

            // 4.探索当前格子周围的点
            for(const auto & dir : directions)  // 直接拷贝
            {
                int nx = current->x + dir.first;
                int ny = current->y + dir.second;

                // 1.判断周围的点是否符合下一个点的标准
                if(nx < 0 || ny<0 || nx>=static_cast<int>(size_x) || ny>=static_cast<int>(size_y))  // 超过地图边界
                {
                    continue;
                }
                if(closed_list[nx][ny])
                {
                    continue;
                }
                if(!isCollisionFree(nx,ny))
                {
                    continue;
                }

                // 2.计算到下一个点的g代价
                double step_cost = std::hypot(dir.first, dir.second);
                double tentative_g = current->g + step_cost;

                // 3.计算h代价
                double h = calculateHeuristic(nx,ny,goal_x,goal_y);

                // 4.将下一个节点作为新的当前节点
                auto neighbor = std::make_shared<AStarNode>(nx,ny,tentative_g,h,current);
                open_list.push(neighbor);
            }
        }

        // 四、死胡同
        throw nav2_core::PlannerException("死胡同");
    }
}

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_custom_planner::AStarPlanner,nav2_core::GlobalPlanner)