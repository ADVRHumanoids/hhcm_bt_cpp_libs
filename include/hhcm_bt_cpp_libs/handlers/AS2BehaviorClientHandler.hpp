#ifndef HHCM_BT_CPP_LIBS_AS2_BEHAVIOR_CLIENT_HANDLER_H
#define HHCM_BT_CPP_LIBS_AS2_BEHAVIOR_CLIENT_HANDLER_H

#include <future>
#include <atomic>
#include <memory>
#include <mutex>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <as2_msgs/msg/behavior_status.hpp>

namespace hhcm_bt {

/**
 * @brief This is not a BT node. It is a Aerostack client wrapper intended to be passed to BT nodes that needs to communicate with 
 * the behavior server of Aerostack2. Such server implements a ROS action server, 4 ServiceServer (modify, stop, pause, resume), 
 * and a behavior_status publisher.
 * With the power of AI suggestions, different interfaces are defined such that nodes that requires only parts (eg only stop service)
 * will get only what they require
 * @note Spinning must be done by this object owner (expect for wait_for_behavior)
 * @note
 * HIDDEN SERVICES
 *  /drone0/BEHAVIORNAME/_action/cancel_goal
    /drone0/BEHAVIORNAME/_action/get_result
    /drone0/BEHAVIORNAME/_action/send_goal
    /drone0/BEHAVIORNAME/_behavior/modify
    /drone0/BEHAVIORNAME/_behavior/pause
    /drone0/BEHAVIORNAME/_behavior/resume
    /drone0/BEHAVIORNAME/_behavior/stop
    * 
    * HIDDEN TOPICS
    * /drone0/BEHAVIORNAME/_action/feedback
    /drone0/BEHAVIORNAME/_action/status
    /drone0/BEHAVIORNAME/_behavior/behavior_status
    */

template <typename ActionType>
class AS2BehaviorActionI {

public:

    enum class GoalAcceptanceStatus
    {
        INVALID,  
        WAITING,   
        ACCEPTED,
        REJECTED
    };

    enum class ResultStatus
    {
        INVALID,
        WAITING,
        SUCCEEDED,
        ABORTED,
        CANCELED
    };

    virtual ~AS2BehaviorActionI() = default;
    virtual bool send_goal(const typename ActionType::Goal& goal_msg) = 0;
    virtual typename AS2BehaviorActionI<ActionType>::GoalAcceptanceStatus get_goal_acceptance_status() const = 0;
    virtual typename AS2BehaviorActionI<ActionType>::ResultStatus get_result_status() const = 0;
    virtual typename std::shared_ptr<const typename ActionType::Result> get_last_result() const = 0;

    virtual std::shared_ptr<const typename ActionType::Goal> get_current_goal() const = 0;

protected:
    // Optional hooks for derived implementations
    virtual void goal_response_callback(
        const typename rclcpp_action::ClientGoalHandle<ActionType>::SharedPtr& goal_handle) = 0;

    virtual void feedback_callback(
        typename rclcpp_action::ClientGoalHandle<ActionType>::SharedPtr,
        const std::shared_ptr<const typename ActionType::Feedback> feedback) = 0;

    virtual void result_callback(
        const typename rclcpp_action::ClientGoalHandle<ActionType>::WrappedResult& result) = 0;
};


class AS2BehaviorPauseI
{
public:
    virtual ~AS2BehaviorPauseI() = default;
    virtual bool pause() = 0;
    virtual bool check_pause_done() = 0;
};

class AS2BehaviorResumeI
{
public:
    virtual ~AS2BehaviorResumeI() = default;
    virtual bool resume() = 0;
    virtual bool check_resume_done() = 0;
};

class AS2BehaviorStopI
{
public:
    virtual ~AS2BehaviorStopI() = default;
    virtual bool stop() = 0;
    virtual bool check_stop_done() = 0;
};

/**
 * @note The server counterpart is implemented with the type of the GoalRequest. Hence,
 * the response is a object with two field: accepted and stamp
 */
template<typename ActionType>
class AS2BehaviorModifyI
{
public:
    using Request = typename ActionType::Impl::SendGoalService::Request;
    using Response = typename ActionType::Impl::SendGoalService::Response;

    enum class ResultStatus
    {
        INVALID,
        WAITING,
        ACCEPTED,
        REJECTED,
    };

    virtual ~AS2BehaviorModifyI() = default;
    virtual bool modify(const typename ActionType::Goal& goal) = 0;
    virtual ResultStatus check_modify_done() = 0;
    virtual std::shared_ptr<const typename ActionType::Goal> get_current_goal() const = 0;


};


template<typename ActionType>
class AS2BehaviorObserverI
{
public:
    virtual ~AS2BehaviorObserverI() = default;

    virtual std::shared_ptr<const typename ActionType::Feedback>
    get_last_feedback() const = 0;

    virtual std::shared_ptr<const typename ActionType::Result>
    get_last_result() const = 0;

    /*
    * if last result state is waiting
    */
    virtual bool in_execution() const = 0;

    virtual std::shared_ptr<const as2_msgs::msg::BehaviorStatus>
    get_last_status() const = 0;
};



/** ****************************************************************** */
template <typename ActionType>
class AS2BehaviorClientHandler 
    : public AS2BehaviorActionI<ActionType>,
      public AS2BehaviorPauseI,
      public AS2BehaviorResumeI,
      public AS2BehaviorStopI,
      public AS2BehaviorModifyI<ActionType>,
      public AS2BehaviorObserverI<ActionType>
{
    
public:
    
    using ModifySrv = typename ActionType::Impl::SendGoalService;

    AS2BehaviorClientHandler(    
        std::shared_ptr<rclcpp::Node> node, 
        const std::string& behavior_name)     
        :  node_(node), behavior_name_(behavior_name)
    { 
        using std::placeholders::_1;
        using std::placeholders::_2;

        action_client_ = rclcpp_action::create_client<ActionType>(
            node, behavior_name_);
        last_goal_acceptance_status_ = AS2BehaviorActionI<ActionType>::GoalAcceptanceStatus::INVALID;
        last_result_status_ = AS2BehaviorActionI<ActionType>::ResultStatus::INVALID;
        send_goal_options_ = typename rclcpp_action::Client<ActionType>::SendGoalOptions();
        send_goal_options_.goal_response_callback = std::bind(&AS2BehaviorClientHandler::goal_response_callback, this, _1);
        send_goal_options_.feedback_callback = std::bind(&AS2BehaviorClientHandler::feedback_callback, this, _1, _2);
        send_goal_options_.result_callback = std::bind(&AS2BehaviorClientHandler::result_callback, this, _1);

        pause_client_ = node->create_client<std_srvs::srv::Trigger>(behavior_name_ + "/_behavior/pause");
        resume_client_ = node->create_client<std_srvs::srv::Trigger>(behavior_name_ + "/_behavior/resume");
        stop_client_ = node->create_client<std_srvs::srv::Trigger>(behavior_name_ + "/_behavior/stop");
        modify_client_ = node->create_client<ModifySrv>(behavior_name_ + "/_behavior/modify");

        _status_sub = node->create_subscription<as2_msgs::msg::BehaviorStatus>(
            behavior_name_ + "/_behavior/behavior_status", 
            rclcpp::QoS(1),
            std::bind(&AS2BehaviorClientHandler::status_clbk, this, _1) 
        );
        
    };

    bool wait_for_behavior(double timeout_sec = -1.0)
    {
        RCLCPP_INFO(logger(),
            "Waiting for action servers, services, and publishers for behavior %s",
            behavior_name_.c_str());

        using namespace std::chrono_literals;

        auto timeout = std::chrono::duration<double>(timeout_sec);

        if (!action_client_->wait_for_action_server(timeout)) {
            RCLCPP_ERROR(logger(),
                        "Action server %s not available within given timeout",
                        behavior_name_.c_str());
            return false;
        }
        if (!pause_client_->wait_for_service(timeout) ||
            !resume_client_->wait_for_service(timeout) ||
            !stop_client_->wait_for_service(timeout) ||
            !modify_client_->wait_for_service(timeout))
        {
            RCLCPP_ERROR(logger(),
                        "One or more services %s not available within given timeout",
                        behavior_name_.c_str());
            return false;
        }

        rclcpp::Rate rate(100);
        if (auto node = node_.lock()) {
            auto start = node->now();

            while (rclcpp::ok())
            {
                rclcpp::spin_some(node);

                {
                    std::lock_guard<std::mutex> lock(status_mutex_);
                    if (last_status_msg_)
                    {
                        break;
                    }
                }

                if (timeout_sec > 0.0 &&
                    (node->now() - start).seconds() > timeout_sec)
                {
                    RCLCPP_WARN(logger(), 
                        "Behavior status publisher for behavior %s not available within given timeout", behavior_name_.c_str());
                    return false;
                }

                rate.sleep();
            }
        } else {
            RCLCPP_ERROR(logger(), "Failed to lock the weak ptr on the node");
            return false;
        }

        RCLCPP_INFO(logger(), "Behavior '%s' ready", behavior_name_.c_str());
        return true;
    };

    bool send_goal(const typename ActionType::Goal& goal_msg) override {

        std::lock_guard<std::mutex> lock(goal_mutex_);
    
        if (goal_handle_ || last_goal_acceptance_status_ == AS2BehaviorActionI<ActionType>::GoalAcceptanceStatus::WAITING) {
            RCLCPP_WARN(logger(), "Goal already in progress, use the modify service to modify it, or stop it");
            return false;
        }

        auto future_goal_accepted = action_client_->async_send_goal(goal_msg, send_goal_options_);
        if (!future_goal_accepted.valid()) {
            RCLCPP_ERROR(logger(), "Failed to issue the goal, strange error");
            return false;
        }

        current_goal_msg_ = std::make_shared<typename ActionType::Goal>(goal_msg);
        last_goal_acceptance_status_ = AS2BehaviorActionI<ActionType>::GoalAcceptanceStatus::WAITING;

        return true;
    };

    typename AS2BehaviorActionI<ActionType>::GoalAcceptanceStatus 
    get_goal_acceptance_status() const override
    {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        return last_goal_acceptance_status_;
    };


    typename AS2BehaviorActionI<ActionType>::ResultStatus
    get_result_status() const override
    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        return last_result_status_;
    }
    bool in_execution() const override
    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        return last_result_status_ == AS2BehaviorActionI<ActionType>::ResultStatus::WAITING;
    }

    std::shared_ptr<const typename ActionType::Goal> get_current_goal() const override
    {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        return current_goal_msg_;
    }

    std::shared_ptr<const typename as2_msgs::msg::BehaviorStatus> get_last_status() const override
    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        return last_status_msg_;
    }
    std::shared_ptr<const typename ActionType::Feedback> get_last_feedback() const override
    {
        std::lock_guard<std::mutex> lock(feedback_mutex_);
        return last_feedback_msg_;
    }
    std::shared_ptr<const typename ActionType::Result> get_last_result() const override
    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        return last_result_msg_;
    }



    //******************************** SERVICES ***************************************/

    bool pause() override
    {
        if (pause_future_.valid() &&
            pause_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        {
            return false;  // already running
        }

        auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
        pause_future_ = pause_client_->async_send_request(req).share();

        return true;
    };

    bool check_pause_done() override
    {
        if (!pause_future_.valid())
            return false;

        if (pause_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
            return false;

        auto response = pause_future_.get();
        pause_future_ = {}; 
        if (!response->success) {
            RCLCPP_ERROR(logger(), "Pause service was not successful");
            return false;
        }

        return true;
    };

    bool resume() override 
    { 
        if (resume_future_.valid() &&
            resume_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        {
            return false;
        }

        auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
        resume_future_ = resume_client_->async_send_request(req).share();

        return true;
    };

    bool check_resume_done() override
    {
        if (!resume_future_.valid())
            return false;

        if (resume_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
            return false;

        auto response = resume_future_.get();
        resume_future_ = {};
        if (!response->success) {
            RCLCPP_ERROR(logger(), "Resume service was not successful");
            return false;
        }

        return true;
    };

    bool stop() override
    {
        if (stop_future_.valid() &&
            stop_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        {
            return false;
        }

        auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
        stop_future_ = stop_client_->async_send_request(req).share();

        return true;
    };

    bool check_stop_done() override
    {
        if (!stop_future_.valid())
            return false;

        if (stop_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
            return false;

        auto response = stop_future_.get();
        stop_future_ = {}; 
        if (!response->success) {
            RCLCPP_ERROR(logger(), "Stop service was not successful");
            return false;
        }

        return true;
    };

    bool modify(const typename ActionType::Goal& goal) override
    {
        if (modify_future_.valid() &&
            modify_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        {
            return false;
        }

        auto req = std::make_shared<typename ModifySrv::Request>();
        req->goal = goal;
        modify_future_ = modify_client_->async_send_request(req).share();

        last_modify_goal_ = std::make_shared<typename ActionType::Goal>(goal);

        return true;
    };

    typename AS2BehaviorModifyI<ActionType>::ResultStatus check_modify_done() override
    {
        if (!modify_future_.valid())
            return AS2BehaviorModifyI<ActionType>::ResultStatus::INVALID;

        auto modify_future_status = modify_future_.wait_for(std::chrono::seconds(0));
        if (modify_future_status ==  std::future_status::deferred) {
            std::cerr << "Strange, ROS async are not deferred usually\n";
            return AS2BehaviorModifyI<ActionType>::ResultStatus::WAITING;
        }
        if (modify_future_status != std::future_status::ready)
            return AS2BehaviorModifyI<ActionType>::ResultStatus::WAITING;

        /* this is the same type of the standard response for the serviceresponse part of the 
        action, hence it contains only fields "accepted" and "stamp" */
        auto actual_response = modify_future_.get();
        modify_future_ = {};

        if (! actual_response->accepted) {
            return AS2BehaviorModifyI<ActionType>::ResultStatus::REJECTED;
        }

        current_goal_msg_ = last_modify_goal_;
        return AS2BehaviorModifyI<ActionType>::ResultStatus::ACCEPTED;
    };

protected:
    void status_clbk (const as2_msgs::msg::BehaviorStatus::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(status_mutex_);
        last_status_msg_ = msg;
    };

    void goal_response_callback(
        const typename rclcpp_action::ClientGoalHandle<ActionType>::SharedPtr& gh) override
    {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        if (!gh) {
            last_goal_acceptance_status_ = AS2BehaviorActionI<ActionType>::GoalAcceptanceStatus::REJECTED;
            goal_handle_.reset();
            current_goal_msg_.reset();
        } else {
            goal_handle_ = gh;
            last_goal_acceptance_status_ = AS2BehaviorActionI<ActionType>::GoalAcceptanceStatus::ACCEPTED;
            {
                std::lock_guard<std::mutex> lock(result_mutex_);
                last_result_status_ = AS2BehaviorActionI<ActionType>::ResultStatus::WAITING;
                last_result_msg_.reset();
            }
        }
    }


    void feedback_callback (
        typename rclcpp_action::ClientGoalHandle<ActionType>::SharedPtr,
        const std::shared_ptr<const typename ActionType::Feedback> feedback) override {

        std::lock_guard<std::mutex> lock(feedback_mutex_);
        last_feedback_msg_ = feedback;
    };


    void result_callback(
        const typename rclcpp_action::ClientGoalHandle<ActionType>::WrappedResult& wrapped_result
    ) override
    {
        {
        std::lock_guard<std::mutex> lock(result_mutex_);

            switch (wrapped_result.code)
            {
                case rclcpp_action::ResultCode::SUCCEEDED:
                    last_result_status_ = AS2BehaviorActionI<ActionType>::ResultStatus::SUCCEEDED;
                    break;

                case rclcpp_action::ResultCode::ABORTED:
                    last_result_status_ = AS2BehaviorActionI<ActionType>::ResultStatus::ABORTED;
                    break;

                case rclcpp_action::ResultCode::CANCELED:
                    last_result_status_ = AS2BehaviorActionI<ActionType>::ResultStatus::CANCELED;
                    break;

                default:
                    last_result_status_ = AS2BehaviorActionI<ActionType>::ResultStatus::ABORTED;
                    break;
            }

            if (wrapped_result.result)
                last_result_msg_ = wrapped_result.result;
            else
                last_result_msg_.reset();
        }

        {
            std::lock_guard<std::mutex> lock(goal_mutex_);
            goal_handle_.reset();
            current_goal_msg_.reset();
            last_goal_acceptance_status_ = AS2BehaviorActionI<ActionType>::GoalAcceptanceStatus::INVALID;
        }
    }


    rclcpp::Logger logger() const
    {
        if (auto node = node_.lock())
            return node->get_logger().get_child(behavior_name_);
        return rclcpp::get_logger(behavior_name_);
    };

    rclcpp::Clock::SharedPtr clock() const
    {
        if (auto node = node_.lock())
        {
            return node->get_clock();
        }
        return std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    };

private:

    std::weak_ptr<rclcpp::Node> node_;

    const std::string behavior_name_;

    typename rclcpp_action::Client<ActionType>::SharedPtr action_client_;
    std::shared_ptr<typename ActionType::Goal> current_goal_msg_;
    typename rclcpp_action::ClientGoalHandle<ActionType>::SharedPtr goal_handle_;
    typename rclcpp_action::Client<ActionType>::SendGoalOptions send_goal_options_;
    typename AS2BehaviorActionI<ActionType>::GoalAcceptanceStatus last_goal_acceptance_status_;
    mutable std::mutex goal_mutex_;
    std::shared_ptr<const typename ActionType::Feedback> last_feedback_msg_; 
    mutable std::mutex feedback_mutex_;
    typename AS2BehaviorActionI<ActionType>::ResultStatus last_result_status_;
    std::shared_ptr<const typename ActionType::Result> last_result_msg_;
    mutable std::mutex result_mutex_;

    typename rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr pause_client_;
    typename rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr resume_client_;
    typename rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_client_;

    typename rclcpp::Client<typename ActionType::Impl::SendGoalService>::SharedPtr modify_client_;
    typename rclcpp::Client<ModifySrv>::SharedFuture modify_future_;
    std::shared_ptr<typename ActionType::Goal> last_modify_goal_;

    typename rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture pause_future_;
    typename rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture resume_future_;
    typename rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture stop_future_;

    typename rclcpp::Subscription<as2_msgs::msg::BehaviorStatus>::SharedPtr _status_sub;
    std::shared_ptr<const typename as2_msgs::msg::BehaviorStatus> last_status_msg_;
    mutable std::mutex status_mutex_;


};

} //namespace


#endif //HHCM_BT_CPP_LIBS_AS2_BEHAVIOR_CLIENT_HANDLER_H


