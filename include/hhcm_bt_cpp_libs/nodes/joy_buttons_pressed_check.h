#pragma once

#include <behaviortree_cpp/condition_node.h>
#include <sensor_msgs/msg/joy.hpp>

namespace hhcm_bt
{

class JoyButtonsPressedCheck : public BT::ConditionNode
{
public:
    JoyButtonsPressedCheck(
      const std::string & node_name,
      const BT::NodeConfiguration & conf);

    static BT::PortsList providedPorts();

    BT::NodeStatus tick() override;

};

}//namespace