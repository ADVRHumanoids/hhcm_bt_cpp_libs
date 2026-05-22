#include <hhcm_bt_cpp_libs/handlers/TF.hpp>

using hhcm_bt::TF;

TF::TF(std::shared_ptr<const rclcpp::Clock> clock) : clock_(clock) {}

bool TF::add_TF(const std::string& from, const std::string& to) {
    
    std::pair<std::string, std::string> key = std::make_pair(from, to);
    return add_TF(key);
    
}
bool TF::add_TF(const std::pair<std::string, std::string> & key ) {
    
    if (key.first.size() == 0) {
        std::cerr << "TF::addTf ERROR: first frame is empty\n";
        return false;
    }
    if (key.first.size() == 0) {
        std::cerr << "TF::addTf ERROR: second frame is empty\n";
        return false;
    }

    //stack overflow fast lookup
    auto lb = x_T_x.lower_bound(key);
    
    if(lb != x_T_x.end() && !(x_T_x.key_comp()(key, lb->first)))
    { 
    }
    else
    {
        //std::cout << "inserting " << from << "   " << to << std::endl;
        x_T_x.insert(lb, std::map<std::pair<std::string, std::string>, tf2::Stamped<tf2::Transform> >::value_type(key, tf2::Stamped<tf2::Transform>()));
    }
    
    return true;
}

bool TF::get_TF(const std::string& from, const std::string& to, 
    tf2::Stamped<tf2::Transform> &transform, 
    const double &timeout) {
    
    std::pair<std::string, std::string> key = std::make_pair(from, to);
    return get_TF(key, transform, timeout);
}

bool TF::get_TF(const std::pair<std::string, std::string>& key, 
    tf2::Stamped<tf2::Transform> &transform,
    const double &timeout) {

    auto it = x_T_x.find(key);

    if (it == x_T_x.end()) {
        std::cerr << std::format(
            "TF::getTf ERROR: pair '{} , {}' not found\n",
            key.first,
            key.second
        );
        return false;
    }

    rclcpp::Time now = clock_->now();
    //note toRclcpp() would convert to a different clock, making the difference later to throw
    rclcpp::Time transform_time(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            it->second.stamp_.time_since_epoch()
        ).count(),
        clock_->get_clock_type()
    );

    rclcpp::Duration diff = now - transform_time;

    if (timeout > 0 && diff > rclcpp::Duration::from_seconds(timeout) ) {
        if (key.first.compare("laser") != 0 && key.second.compare("laser") != 0) {
            std::cerr << std::format(
                "TF::getTf ERROR: pair '{}, {}' has too old stamp: now({}s), tf_stamp({}s), diff({}s)\n",
                key.first,
                key.second,
                now.seconds(),
                transform_time.seconds(),
                diff.seconds()
            );
        }
        return false;
    }

    transform = it->second;

    return true;
}
