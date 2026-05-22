#include <hhcm_bt_cpp_libs/handlers/TFHandler.hpp>

using hhcm_bt::TFHandler;

TFHandler::TFHandler(std::shared_ptr<rclcpp::Node> node) : 
    node_(node)
{
    
    tf_internal_ = std::make_shared<hhcm_bt::TF>(node->get_clock());
    tf = tf_internal_;
    
    //last_time = rclcpp::TIME_MIN;
    
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    
}


bool TFHandler::update_tf()
{
    //if ((ros::Time::now() - last_time) > ros::Duration(0.2)) { //to avoid ros warning tf repeated data
    
        for (auto & it: tf_internal_->x_T_x) {
            try {
                tf2::fromMsg(
                    tf_buffer_->lookupTransform(it.first.first, it.first.second, tf2::TimePointZero),
                    it.second);
            }
                
            catch (tf2::TransformException &ex) {
                RCLCPP_WARN(logger(),"TFHandler::update_tf() Error: %s", ex.what());
                continue;
            }

        }
        
        //last_time = ros::Time::now();
    //}
    
    return true;
}

bool TFHandler::wait_for_transform(const double& sec_to_wait)
{
    if (tf_internal_->x_T_x.empty()) {
        std::cerr << "[TFHandler] Internal map is empty, nothing to wait for\n";
        return false;
    }

    const auto first_pair = tf_internal_->x_T_x.begin()->first;

    return wait_for_transform(first_pair.first, first_pair.second, sec_to_wait);

}

bool TFHandler::wait_for_transform(const std::string& from, const std::string& to, const double& sec_to_wait)
{
    uint32_t count = 0;

    auto node = node_.lock();
    if (!node) {
        throw std::runtime_error("TFHandler::waitForRos Node expired");
    }

    rclcpp::Rate rate(10.0);  // 0.1s

    while (rclcpp::ok() && (sec_to_wait <= 0.0001 || count < sec_to_wait*10))
    {
        try {
            auto transform = tf_buffer_->lookupTransform(
                from,
                to,
                tf2::TimePointZero
            );

            RCLCPP_INFO(
                node->get_logger(),
                "Transform %s_T_%s ready!",
                from.c_str(), to.c_str()
            );

            return true;
        }
        catch (const tf2::TransformException& ex) {

            RCLCPP_WARN_THROTTLE(
                node->get_logger(),
                *node->get_clock(),
                5000,
                "Transform %s_T_%s NOT ready ... (%s)",
                from.c_str(), to.c_str(), ex.what()
            );

            count++;
            rate.sleep();
        }
    }
    return true;
}

rclcpp::Logger TFHandler::logger()
{
    if(auto node = node_.lock())
    {
        return node->get_logger();
    }
    return rclcpp::get_logger("TFHandler");
}