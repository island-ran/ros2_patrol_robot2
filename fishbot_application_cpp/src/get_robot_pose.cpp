#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"  // 提供消息接口
#include "tf2/LinearMath/Quaternion.h"  // 提供tf2：Quaternion类（四元数）（欧拉角转四元数）
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"  // 消息类型转换函数
#include "tf2_ros/transform_listener.h"   // 坐标监听类
#include "tf2_ros/buffer.h" // 提供Buffer
#include "tf2/utils.h"  // 提供了四元数转欧拉角
#include "chrono"

using namespace std::chrono_literals;

class TFListener : public rclcpp::Node
{
private:
    std::shared_ptr<tf2_ros::TransformListener> listener_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::shared_ptr<tf2_ros::Buffer> buffer_;

public:
    TFListener(/* args */):Node("tf_listener")
    {
        this->buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        this->listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_,this);
        //this->publish_tf();
        timer_=this->create_wall_timer(1s, std::bind(&TFListener::getTransform,this));
    }
    

    void getTransform()
    {
        // 到buffer_里查询坐标关系
        try
        {
            // 查询坐标关系
            const auto transform = buffer_->lookupTransform("map","base_footprint",rclcpp::Time(0),rclcpp::Duration::from_seconds(1.0f));
            
            // 获取查询结果
            auto translation = transform.transform.translation;
            auto rotation = transform.transform.rotation;
            double y,p,r;
            tf2::getEulerYPR(rotation,y,p,r);

            // 打印
            RCLCPP_INFO(get_logger(),"平移：%f,%f,%f",translation.x,translation.y,translation.z);
            RCLCPP_INFO(get_logger(),"旋转：%f,%f,%f",y,p,r);
        }
        catch(const std::exception& e)
        {
            RCLCPP_INFO(get_logger(),"%s",e.what());
        }
        
    }
    
};

int main(int argc, char*argv[])
{
    rclcpp::init(argc,argv);
    auto node = std::make_shared<TFListener>();

    rclcpp::spin(node);
    rclcpp::shutdown();
}

