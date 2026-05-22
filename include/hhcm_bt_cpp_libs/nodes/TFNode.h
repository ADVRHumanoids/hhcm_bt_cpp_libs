#ifndef HHCM_BT_CPP_LIBS_TF_READER_NODE_H
#define HHCM_BT_CPP_LIBS_TF_READER_NODE_H

#include <behaviortree_cpp/action_node.h>
#include <hhcm_bt_cpp_libs/handlers/TF.hpp>

#include <hhcm_bt_cpp_libs/ports/PortTf2Conversions.h>

namespace hhcm_bt {

/**
 * @brief example-debug class that read from the tf "database" and put the
 * wanted transform in the blackboard
 */
class TFToBBNode : public BT::SyncActionNode {

public:
    TFToBBNode(const std::string& name, const BT::NodeConfig& config, TF::Ptr tf);
    
    static BT::PortsList providedPorts();

    BT::NodeStatus tick() override;
private:
    TF::Ptr _tf;
};

/**
 * @brief example-debug class that read a wanted tf
 */
class TFFromBBNode : public BT::SyncActionNode {

public:
    TFFromBBNode(const std::string& name, const BT::NodeConfig& config);
    
    static BT::PortsList providedPorts();

    BT::NodeStatus tick() override;
private:

};

} //namespace


#endif //HHCM_BT_CPP_LIBS_TF_READER_NODE_H
