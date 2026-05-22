#include <hhcm_bt_cpp_libs/nodes/TFNode.h>

using hhcm_bt::TFToBBNode;

TFToBBNode::TFToBBNode(const std::string& name, const BT::NodeConfig& config, TF::Ptr tf)
    : BT::SyncActionNode(name, config), _tf(tf)
{

    auto ref_frame_exp = getInput<std::string>("ref_frame"); 
    auto target_frame_exp = getInput<std::string>("target_frame"); 

    if (!ref_frame_exp) {
        throw BT::RuntimeError("ref_frame port is empty!");
    }        
    if (!target_frame_exp) {
        throw BT::RuntimeError("target_frame port is empty!");
    }

    std::string ref_frame = ref_frame_exp.value();
    std::string target_frame = target_frame_exp.value();

    if (! _tf->add_TF(ref_frame, target_frame)) {
        throw BT::RuntimeError("add tf returned false");
    }

}
    
BT::PortsList TFToBBNode::providedPorts()
{
    return { BT::InputPort<std::string>("ref_frame"),
            BT::InputPort<std::string>("target_frame"),
            BT::OutputPort<tf2::Stamped<tf2::Transform>>("transform")
    };
}

BT::NodeStatus TFToBBNode::tick()
{

    auto ref_frame_exp = getInput<std::string>("ref_frame"); 
    auto target_frame_exp = getInput<std::string>("target_frame"); 

    if (!ref_frame_exp) {
        throw BT::RuntimeError("ref_frame port is empty!");
    }        
    if (!target_frame_exp) {
        throw BT::RuntimeError("target_frame port is empty!");
    }

    std::string ref_frame = ref_frame_exp.value();
    std::string target_frame = target_frame_exp.value();

    tf2::Stamped<tf2::Transform> transform;

    if (! _tf->get_TF(ref_frame, target_frame, transform, 1.5)) {
        return BT::NodeStatus::FAILURE;
    }
    

    setOutput("transform", transform);

    return BT::NodeStatus::SUCCESS;
}


/******************** */
using hhcm_bt::TFFromBBNode;


TFFromBBNode::TFFromBBNode(const std::string& name, const BT::NodeConfig& config)
    : BT::SyncActionNode(name, config)
{

}
    
BT::PortsList TFFromBBNode::providedPorts()
{
    return { BT::InputPort<tf2::Stamped<tf2::Transform>>("transform")};
}

BT::NodeStatus TFFromBBNode::tick()
{

    auto transform_exp = getInput<tf2::Stamped<tf2::Transform>>("transform"); 

    if (!transform_exp) {
        std::cerr << "Transform port is empty!\n";
        return BT::NodeStatus::FAILURE;
    }        

    tf2::Stamped<tf2::Transform> transform = transform_exp.value();

    std::cout << "Retrieved tf from blackboard is:\n" << BT::toStr(transform) << std::endl;
    
    return BT::NodeStatus::SUCCESS;
}
