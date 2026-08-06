#include <hhcm_bt_cpp_libs/nodes/joy_button_pressed_check.h>

using hhcm_bt::JoyButtonPressedCheck;

JoyButtonPressedCheck::JoyButtonPressedCheck(
    const std::string & node_name,
    const BT::NodeConfiguration & conf) :
    BT::ConditionNode(node_name, conf) 
{}

BT::PortsList JoyButtonPressedCheck::providedPorts() {
    return {
        BT::InputPort<sensor_msgs::msg::Joy>("joy_msg"),
        BT::InputPort<uint>("btn_index", 0, "index of the button to check")
    };
}

BT::NodeStatus JoyButtonPressedCheck::tick() {
    auto joy_msg_exp = getInput<sensor_msgs::msg::Joy>("joy_msg");
    if (!joy_msg_exp) {
        throw BT::RuntimeError("missing required input 'joy_msg': ", joy_msg_exp.error() );
    }  
    sensor_msgs::msg::Joy joy_msg = joy_msg_exp.value();

    uint i = getInput<uint>("btn_index").value();
    if (i >= joy_msg.buttons.size()) {
        throw BT::RuntimeError("Index too big for the buttons vector of the joy message");
    }

    return (joy_msg.buttons.at(i) > 0) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}