#ifndef HHCM_BT_CPP_LIBS_PRINT_BB_ENTRY_NODE_JOINT_STATE_H
#define HHCM_BT_CPP_LIBS_PRINT_BB_ENTRY_NODE_JOINT_STATE_H

#include <hhcm_bt_cpp_libs/PrintBBEntryNode.h>
#include <sensor_msgs/msg/JointState.hpp>

namespace hhcm_bt {

class PrintBBEntryNodeJointState : public PrintBBEntryNode<sensor_msgs::msg::JointState>
{

public:
    PrintBBEntryNodeJointState(const std::string& name, const BT::NodeConfig& config): PrintBBEntryNode(name, config)
    {
    }

    virtual BT::NodeStatus tick() override {
        auto val_exp = getLockedPortContent("entry");

        if(val_exp->empty())
        {
            std::cout << "[" << name() << "] no variable found " << std::endl;
            return BT::NodeStatus::FAILURE;

        } else if (sensor_msgs::msg::JointState* j_state = val_exp->castPtr<sensor_msgs::msg::JointState>()) {
            std::cout << "[" << name() << "] Joint state value are: \n";
            for (int i=0; i<j_state->name.size(); i++) {
                std::cout << 
                    "name: " << j_state->name[i] << "\n" <<
                    "position: " << j_state->position[i] << "\n" <<
                    "velocity: " << j_state->velocity[i] << "\n" <<
                    "effort: " << j_state->effort[i] << std::endl;
            }
        } else {
            std::cout << "[" << name() << "] no variable found " << std::endl;
            return BT::NodeStatus::FAILURE;

        }
        return BT::NodeStatus::SUCCESS;
    };

};

} //namespace


#endif //HHCM_BT_CPP_LIBS_PRINT_BB_ENTRY_NODE_JOINT_STATE_H