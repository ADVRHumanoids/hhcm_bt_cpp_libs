#ifndef HHCM_BT_CPP_LIBS_TF_H
#define HHCM_BT_CPP_LIBS_TF_H

#include <format>

#include <rclcpp/rclcpp.hpp>
#include <tf2/transform_datatypes.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2_ros/buffer_interface.hpp>


namespace hhcm_bt {

/**
 * @brief This struct is intended to have a unique tf listener
 * that fills the requested tf at each loop. The handler
 * is created in the main, outside the tree. Each node that 
 * necessitate a tf, will have the TF::Ptr as constructor 
 * argument, such that to read the necessary tf, that can be
 * added with addTf in the initialization of the node.
 * The handler will check every added tf and find the relative
 * transforms.
 * 
 */
struct TF {

    friend class TFHandler;

public:
    typedef std::shared_ptr<TF> Ptr;
    typedef std::shared_ptr<const TF> ConstPtr;

    TF(std::shared_ptr<const rclcpp::Clock> clock);

    TF() = delete;
    //non copyable, only one instance must exist and shared among everyone with pointers
    TF(const TF&) = delete;
    TF& operator=(const TF&) = delete;

    bool add_TF(const std::pair<std::string, std::string>& key);
    bool add_TF(const std::string& from, const std::string& to);

    bool get_TF(const std::pair<std::string, std::string>& key, 
        tf2::Stamped<tf2::Transform> &transform,
        const double &too_old_thresh = 1.0);
    bool get_TF(const std::string& from, const std::string& to, 
        tf2::Stamped<tf2::Transform> &transform, 
        const double &too_old_thresh = 1.0);
    
private:
    std::shared_ptr<const rclcpp::Clock> clock_;
    std::map<std::pair<std::string, std::string>, tf2::Stamped<tf2::Transform> > x_T_x;
    
};
    
} //namespace

#endif //HHCM_BT_CPP_LIBS_TF_H
