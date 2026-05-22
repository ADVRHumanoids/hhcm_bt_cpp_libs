#include <hhcm_bt_cpp_libs/EmptySrvRosClientNode.h>

using hhcm_bt::EmptySrvRosClientNode;

EmptySrvRosClientNode::EmptySrvRosClientNode(
        const std::string& name, const BT::NodeConfig & conf, 
        ros::NodeHandle* nh, const std::string& service_name) :
        BT::RosServiceNode<std_srvs::Empty>(name, conf, nh, service_name)
{

}

BT::PortsList EmptySrvRosClientNode::providedPorts() {

    return providedBasicPorts({});
}


bool EmptySrvRosClientNode::prepareRequest(RequestType& request) {

    return true;

}    

BT::NodeStatus EmptySrvRosClientNode::onResponse( const ResponseType& res) {

    return BT::NodeStatus::SUCCESS;
}