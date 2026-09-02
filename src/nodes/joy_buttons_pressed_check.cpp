#include <hhcm_bt_cpp_libs/nodes/joy_buttons_pressed_check.h>

using hhcm_bt::JoyButtonsPressedCheck;

JoyButtonsPressedCheck::JoyButtonsPressedCheck(
    const std::string & node_name,
    const BT::NodeConfiguration & conf) :
    BT::ConditionNode(node_name, conf) 
{}

BT::PortsList JoyButtonsPressedCheck::providedPorts() {
    return {
        BT::InputPort<sensor_msgs::msg::Joy>("joy_msg"),
        BT::InputPort<std::vector<int>>("btn_indeces", {0}, "indeces of the button to check, ; separated")
    };
}

BT::NodeStatus JoyButtonsPressedCheck::tick() {
    auto joy_msg_exp = getInput<sensor_msgs::msg::Joy>("joy_msg");
    if (!joy_msg_exp) {
        throw BT::RuntimeError("missing required input 'joy_msg': ", joy_msg_exp.error() );
    }  
    sensor_msgs::msg::Joy joy_msg = joy_msg_exp.value();

    auto indeces = getInput<std::vector<int>>("btn_indeces").value();
    for (const auto& i: indeces) {
        if (i >= (int)joy_msg.buttons.size()) {
            throw BT::RuntimeError("Index too big for the buttons vector of the joy message");
        }
        if (joy_msg.buttons.at(i) > 0) { //just one button pressed is enough for succeeding
            return BT::NodeStatus::SUCCESS;
        }
    }

    return BT::NodeStatus::FAILURE;
}