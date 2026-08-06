#include <hhcm_bt_cpp_libs/nodes/joy_axis_moved_check.h>

using hhcm_bt::JoyAxisMovedCheck;

JoyAxisMovedCheck::JoyAxisMovedCheck(
    const std::string & node_name,
    const BT::NodeConfiguration & conf) :
    BT::ConditionNode(node_name, conf) 
{}

BT::PortsList JoyAxisMovedCheck::providedPorts() {
    return {
        BT::InputPort<sensor_msgs::msg::Joy>("joy_msg"),
        BT::InputPort<uint>("ax_index", 0, "index of the axis to check"),
        BT::InputPort<float>("threshold", 0.001, "threshold for axis movement")
    };
}

BT::NodeStatus JoyAxisMovedCheck::tick() {
    auto joy_msg_exp = getInput<sensor_msgs::msg::Joy>("joy_msg");
    if (!joy_msg_exp) {
        throw BT::RuntimeError("missing required input 'joy_msg': ", joy_msg_exp.error() );
    }  
    sensor_msgs::msg::Joy joy_msg = joy_msg_exp.value();

    uint i = getInput<uint>("ax_index").value();
    if (i >= joy_msg.axes.size()) {
        throw BT::RuntimeError("Index too big for the axes vector of the joy message");
    }

    float threshold = getInput<float>("threshold").value();
    return (std::abs(joy_msg.axes.at(i)) >= threshold) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}