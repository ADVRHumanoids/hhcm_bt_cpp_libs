#ifndef HHCM_BT_CPP_LIBS_EmptySrvRosClientNode_H
#define HHCM_BT_CPP_LIBS_EmptySrvRosClientNode_H

#include <hhcm_bt_cpp_libs/behaviortree_ros/RosServiceNode.h>
#include <std_srvs/Empty.h>

namespace hhcm_bt {

/**
 * This is a BT node, hence used inside the BT to call an external ros service being a ROS client
 */
class EmptySrvRosClientNode : public BT::RosServiceNode<std_srvs::Empty> 
{

public:

    EmptySrvRosClientNode(
        const std::string& name, const BT::NodeConfig & conf,
        ros::NodeHandle* nh, const std::string& service_name);

    virtual ~EmptySrvRosClientNode() {};

    virtual bool prepareRequest(RequestType& request) override;
        
    static BT::PortsList providedPorts();
    
    virtual BT::NodeStatus onResponse( const ResponseType& res) override;

private:

};

} //namespace
    

#endif //HHCM_BT_CPP_LIBS_EmptySrvRosClientNode_H
