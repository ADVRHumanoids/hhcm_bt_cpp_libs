#ifndef HHCM_BT_CPP_LIBS_TF_HANDLER_H
#define HHCM_BT_CPP_LIBS_TF_HANDLER_H

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <hhcm_bt_cpp_libs/handlers/TF.hpp>


namespace hhcm_bt {

/**
 * @brief This class is intended to have a unique tf listener
 * that fills the requested tf at each loop. The handler
 * is created in the main, outside the tree. Each node that 
 * necessitate a tf, will have the TF::Ptr as constructor 
 * argument, such that to read the necessary tf, that can be
 * added with addTf in the initialization of the node.
 * The handler will check every added tf and find the relative
 * transforms.
 * 
 */
class TFHandler {
    
public:
    TFHandler(std::shared_ptr<rclcpp::Node> node);
    
    bool update_tf(); 
    bool wait_for_transform(const double& sec_to_wait = 0.0);
    bool wait_for_transform(const std::string &from, const std::string &to, const double& sec_to_wait = 0.0);
    
    hhcm_bt::TF::Ptr tf;

  
private:

    rclcpp::Logger logger();
    
    std::weak_ptr<rclcpp::Node> node_;
    hhcm_bt::TF::Ptr tf_internal_;
    
    //ros::Time last_time_;
    
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  
};
    
} //namespace

#endif //HHCM_BT_CPP_LIBS_TF_HANDLER_H
