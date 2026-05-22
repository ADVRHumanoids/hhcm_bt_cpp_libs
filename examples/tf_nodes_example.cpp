
#include <rclcpp/rclcpp.hpp>
#include <behaviortree_cpp/bt_factory.h>

#include <hhcm_bt_cpp_libs/handlers/TFHandler.hpp>
#include <hhcm_bt_cpp_libs/nodes/TFNode.h>

#include <ament_index_cpp/get_package_share_directory.hpp>

using namespace std::chrono_literals;

class BTExecutor : public rclcpp::Node
{
public:

    BTExecutor(): Node("tf_nodes_example") {}

    void initialize()
    {
        declare_parameter("rate", 100.0);
        const double rate = this->get_parameter("rate").as_double();

        tf_handler_ = std::make_unique<hhcm_bt::TFHandler>(shared_from_this());

        BT::BehaviorTreeFactory factory;

        BT::RosNodeParams params;
        params.nh = shared_from_this();

        factory.registerNodeType<hhcm_bt::TFToBBNode>("TFToBBNode", tf_handler_->tf);
        factory.registerNodeType<hhcm_bt::TFFromBBNode>("TFFromBBNode");


        std::string pkg_path =
            ament_index_cpp::get_package_share_directory("hhcm_bt_cpp_libs");

        std::string xml_file = pkg_path + "/xml/TF_example.xml";

        factory.registerBehaviorTreeFromFile(xml_file);
        tree_ = factory.createTree("TF_example");

        BT::printTreeRecursively(tree_.rootNode());

        status_ = BT::NodeStatus::IDLE;

        tf_handler_->wait_for_transform();
        
        period_sec_ = std::chrono::duration<double>(1.0 / rate);
        timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(period_sec_),
            std::bind(&BTExecutor::tick_tree, this)
        );
    }

private:
    std::chrono::duration<double> period_sec_;

    BT::Tree tree_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::unique_ptr<hhcm_bt::TFHandler> tf_handler_;

    BT::NodeStatus status_;
    void tick_tree()
    {
        auto t_start = std::chrono::steady_clock::now();

        if (rclcpp::ok() && (status_ == BT::NodeStatus::IDLE || status_ == BT::NodeStatus::RUNNING)) {

            tf_handler_->update_tf();

            status_ = tree_.tickExactlyOnce();

            RCLCPP_INFO(this->get_logger(), "Ticked with status: %s", BT::toStr(status_).c_str());

            if (status_ == BT::NodeStatus::SUCCESS || status_ == BT::NodeStatus::FAILURE) {
                RCLCPP_INFO(this->get_logger(), "Tree finished with status: %s", BT::toStr(status_).c_str());
                timer_->cancel();
                status_ = BT::NodeStatus::IDLE;
                tree_.haltTree();
                rclcpp::shutdown();
            }
        }

        auto t_end = std::chrono::steady_clock::now();

        auto interval_sec = std::chrono::duration<double>(t_end-t_start);
        if ( interval_sec > period_sec_) {
            RCLCPP_ERROR(this->get_logger(), "EXCEEDING RATE! %f>%f", interval_sec.count(), period_sec_.count());
        }
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<BTExecutor>();
    node->initialize();

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}