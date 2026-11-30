#pragma once
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/create_timer.hpp>
#include <algorithm>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
namespace fame_runtime {
inline rclcpp::Node::SharedPtr node;
inline void init(int argc, char **argv, const char *name) {
  rclcpp::init(argc, argv);
  node = std::make_shared<rclcpp::Node>(name);
}
inline void spin() { rclcpp::spin(node); }
inline auto now() { return node->now(); }
using Time = rclcpp::Time;
using Timer = rclcpp::TimerBase::SharedPtr;
using Subscriber = rclcpp::SubscriptionBase::SharedPtr;
using ServiceServer = rclcpp::ServiceBase::SharedPtr;
struct TimerEvent { Time last_real, current_real; };

class Publisher {
  rclcpp::PublisherBase::SharedPtr base_;
public:
  Publisher() = default;
  explicit Publisher(rclcpp::PublisherBase::SharedPtr base) : base_(std::move(base)) {}
  size_t getNumSubscribers() const { return base_->get_subscription_count(); }
  template<class Message> void publish(const Message &msg) const {
    auto publisher=std::dynamic_pointer_cast<rclcpp::Publisher<Message>>(base_);
    if (!publisher) throw std::logic_error("FAME publisher type mismatch");
    publisher->publish(msg);
  }
};

template<class Service> class ServiceClient {
  rclcpp::Node::SharedPtr io_;
  typename rclcpp::Client<Service>::SharedPtr client_;
public:
  ServiceClient() = default;
  explicit ServiceClient(const std::string &name) {
    static unsigned sequence=0;
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    io_=std::make_shared<rclcpp::Node>(std::string(node->get_name())+"_solver_client_"+std::to_string(++sequence),
                                       node->get_namespace(),options);
    client_=io_->create_client<Service>(name);
  }
  bool call(const typename Service::Request &req) {
    if (!client_->wait_for_service(std::chrono::seconds(1))) return false;
    auto result=client_->async_send_request(std::make_shared<typename Service::Request>(req));
    if (rclcpp::spin_until_future_complete(io_,result,std::chrono::seconds(3)) != rclcpp::FutureReturnCode::SUCCESS) {
      client_->remove_pending_request(result);
      return false;
    }
    return bool(result.get());
  }
};

class NodeContext {
public:
  NodeContext() = default;
  explicit NodeContext(const char*) {}
  template<class T> void param(std::string name,T &target,const T &fallback) const {
    std::replace(name.begin(),name.end(),'/','.');
    if (!node->has_parameter(name)) node->declare_parameter<T>(name,fallback);
    target=node->get_parameter(name).get_value<T>();
  }
  template<class M> Publisher advertise(const std::string &topic,size_t depth) const {
    return Publisher(node->create_publisher<M>(topic,depth));
  }
  template<class M,class C> Subscriber subscribe(const std::string &topic,size_t depth,
      void(C::*cb)(const std::shared_ptr<const M>&),C* obj) const {
    return node->create_subscription<M>(topic,depth,[obj,cb](std::shared_ptr<const M> msg){ (obj->*cb)(msg); });
  }
  template<class C> Timer createTimer(const rclcpp::Duration &period,
      void(C::*cb)(const TimerEvent&),C* obj) const {
    auto clock=node->get_clock();
    return rclcpp::create_timer(node,clock,period,[obj,cb,clock,last=std::make_shared<Time>(clock->now())]() {
      auto current=clock->now();
      (obj->*cb)(TimerEvent{*last,current});
      *last=current;
    });
  }
  template<class S> ServiceClient<S> serviceClient(const std::string &name,bool) const {
    return ServiceClient<S>(name);
  }
};
}
#define ROS_INFO(...) RCLCPP_INFO(fame_runtime::node->get_logger(), __VA_ARGS__)
#define ROS_WARN(...) RCLCPP_WARN(fame_runtime::node->get_logger(), __VA_ARGS__)
#define ROS_ERROR(...) RCLCPP_ERROR(fame_runtime::node->get_logger(), __VA_ARGS__)
#define ROS_INFO_STREAM(x) RCLCPP_INFO_STREAM(fame_runtime::node->get_logger(), x)
#define ROS_WARN_STREAM(x) RCLCPP_WARN_STREAM(fame_runtime::node->get_logger(), x)
#define ROS_INFO_ONCE(...) RCLCPP_INFO_ONCE(fame_runtime::node->get_logger(), __VA_ARGS__)
#define ROS_INFO_THROTTLE(t, ...) RCLCPP_INFO_THROTTLE(fame_runtime::node->get_logger(), *fame_runtime::node->get_clock(), static_cast<int64_t>((t)*1000), __VA_ARGS__)
#define ROS_WARN_THROTTLE(t, ...) RCLCPP_WARN_THROTTLE(fame_runtime::node->get_logger(), *fame_runtime::node->get_clock(), static_cast<int64_t>((t)*1000), __VA_ARGS__)
#define ROS_INFO_STREAM_THROTTLE(t, x) RCLCPP_INFO_STREAM_THROTTLE(fame_runtime::node->get_logger(), *fame_runtime::node->get_clock(), static_cast<int64_t>((t)*1000), x)
#define ROS_ERROR_COND(cond, ...) do { if(cond) { ROS_ERROR(__VA_ARGS__); } } while(false)
#define ROS_ASSERT(cond) do { if(!(cond)) throw std::runtime_error("FAME invariant: " #cond); } while(false)
#define ROS_BREAK() throw std::runtime_error("FAME invariant violated")
