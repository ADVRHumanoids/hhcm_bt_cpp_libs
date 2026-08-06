#pragma once

#include <behaviortree_cpp/condition_node.h>
#include <sensor_msgs/msg/joy.hpp>

namespace hhcm_bt
{

class JoyButtonPressedCheck : public BT::ConditionNode
{
public:
    JoyButtonPressedCheck(
      const std::string & node_name,
      const BT::NodeConfiguration & conf);

    static BT::PortsList providedPorts();

    BT::NodeStatus tick() override;

};

}//namespace