#ifndef HHCM_BT_CPP_LIBS_ROS_SUB_HANDLER_H
#define HHCM_BT_CPP_LIBS_ROS_SUB_HANDLER_H

#include <rclcpp/rclcpp.hpp>
#include <behaviortree_cpp/blackboard.h>


namespace hhcm_bt {


/**
 * @brief This is not a BT node. It is a ROS sub wrapper which will sub to a callback. Once received the message,
 * the data is put in the BT GLOBAL BLACKBOARD, created externally by this object owner. The owner should also
 * remember to call the ros spin/spinonce in the loop otherwise this callback is not called. 
 */
template <typename SubMsgType>
class RosSubHandler {
    
public:
    
    RosSubHandler(    
        std::shared_ptr<rclcpp::Node> node, 
        const std::string& topic_name, 
        const rclcpp::QoS& qos,
        const std::string& port_name, 
        BT::Blackboard::Ptr blackboard)     
        :  topic_name_(topic_name), port_name_(port_name), blackboard_(blackboard)
    { 
        using std::placeholders::_1;
        sub_ = node->create_subscription<SubMsgType>(
            topic_name_, 
            qos,
            std::bind(&RosSubHandler::clbk, this, _1)
        );

        msg_arrived = false;
        
    };

    bool wait_for_message(std::shared_ptr<rclcpp::Node> node, double timeout_sec = -1.0)
    {
        RCLCPP_INFO(node->get_logger(),
                    "Waiting for message on topic %s...",
                    topic_name_.c_str());

        rclcpp::Rate rate(100);
        auto start = node->now();

        while (rclcpp::ok())
        {
            rclcpp::spin_some(node);

            if (msg_arrived)
            {
                RCLCPP_INFO(node->get_logger(), "... message received");
                return true;
            }

            if (timeout_sec > 0.0 &&
                (node->now() - start).seconds() > timeout_sec)
            {
                RCLCPP_WARN(node->get_logger(), "Timeout waiting for message");
                return false;
            }

            rate.sleep();
        }
        return false;
    }

protected:
    virtual void clbk(const typename SubMsgType::SharedPtr msg) {
        msg_arrived = true;
        blackboard_->set(port_name_, *msg);
    }

private:
    BT::Blackboard::Ptr blackboard_;
    const std::string topic_name_;
    const std::string port_name_;
    std::atomic<bool> msg_arrived;
    typename rclcpp::Subscription<SubMsgType>::SharedPtr sub_;

};

} //namespace


#endif //HHCM_BT_CPP_LIBS_ROS_SUB_HANDLER_H


