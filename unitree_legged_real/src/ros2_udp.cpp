#include "rclcpp/rclcpp.hpp"
#include "unitree_msgs/msg/high_cmd.hpp"
#include "unitree_msgs/msg/high_state.hpp"
#include "unitree_msgs/msg/low_cmd.hpp"
#include "unitree_msgs/msg/low_state.hpp"
#include "unitree_legged_sdk/unitree_legged_sdk.h"
#include "convert.h"

using namespace UNITREE_LEGGED_SDK;
class Custom
{
public:
    UDP low_udp;
    UDP high_udp;

    HighCmd high_cmd = {0};
    HighState high_state = {0};

    LowCmd low_cmd = {0};
    LowState low_state = {0};

public:
    Custom()
        : low_udp(LOWLEVEL),
          high_udp(8090, "192.168.123.161", 8082, sizeof(HighCmd), sizeof(HighState))
    {
        high_udp.InitCmdData(high_cmd);
        low_udp.InitCmdData(low_cmd);
    }
};

class UnitreeInterface : public rclcpp::Node
{
  public:
    UnitreeInterface() : Node("unitree_interface")
    {

      // Unitree Interface Params    
      this->declare_parameter("rate", 0.05);
      this->get_parameter("rate", rate);

      //Qos profile
      auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(1), rmw_qos_profile_default);

      // Subscribers
      cmd_sub_ = this->create_subscription<unitree_msgs::msg::HighCmd>("high_cmd", sub_qos,
        std::bind(&UnitreeInterface::high_cmd_callback, this, std::placeholders::_1));

      // Publishers
      state_pub_ = this->create_publisher<unitree_msgs::msg::HighState>("high_state", 1);

      auto tmp_msg = unitree_msgs::msg::HighCmd();
      auto tmp_ptr = std::make_shared<unitree_msgs::msg::HighCmd>(tmp_msg);
      custom.high_cmd = rosMsg2Cmd(tmp_ptr);
      cmd_epoch_ = now();

      std::chrono::milliseconds rate_ms((int)(rate*1000));
      timer_ = this->create_wall_timer(rate_ms, std::bind(&UnitreeInterface::callback_timer, this));
    }

  private:
    void callback_timer()
    {
        if (!safety_check(cmd_epoch_))
        {
            //RCLCPP_WARN(this->get_logger(), "Zeros!");         
            auto tmp_msg = unitree_msgs::msg::HighCmd();
            tmp_msg.head[0] = 0xFE;
            tmp_msg.head[1] = 0xEF;
            tmp_msg.level_flag = 0;
            tmp_msg.mode = 2;
            tmp_msg.gait_type = 1;
            tmp_msg.speed_level = 0;
            tmp_msg.foot_raise_height = 0.0;
            tmp_msg.body_height = 0.0;
            tmp_msg.velocity[0] = 0.0;
            tmp_msg.velocity[1] = 0.0;
            tmp_msg.yaw_speed = 0.0;
            tmp_msg.reserve = 0;
            
            auto tmp_ptr = std::make_shared<unitree_msgs::msg::HighCmd>(tmp_msg);
            custom.high_cmd = rosMsg2Cmd(tmp_ptr);
            custom.high_udp.SetSend(custom.high_cmd);
            custom.high_udp.Send();
            custom.high_udp.Recv();
            custom.high_udp.GetRecv(custom.high_state);

            auto high_state_ros = unitree_msgs::msg::HighState();
            high_state_ros = state2rosMsg(custom.high_state);

            state_pub_->publish(high_state_ros);
        }
    }

    void high_cmd_callback(const unitree_msgs::msg::HighCmd::SharedPtr msg)
    {
        
        custom.high_cmd = rosMsg2Cmd(msg);
        custom.high_udp.SetSend(custom.high_cmd);
        custom.high_udp.Send();
        custom.high_udp.Recv();
        custom.high_udp.GetRecv(custom.high_state);

        auto high_state_ros = unitree_msgs::msg::HighState();
        high_state_ros = state2rosMsg(custom.high_state);

        state_pub_->publish(high_state_ros);
        cmd_epoch_ = now();

    }

    void lowCmdCallback(const unitree_msgs::msg::LowCmd::SharedPtr msg)
    {

        //printf("lowCmdCallback is running !\t%ld\n", low_count);

        custom.low_cmd = rosMsg2Cmd(msg);

        custom.low_udp.SetSend(custom.low_cmd);
        custom.low_udp.Send();

        unitree_msgs::msg::LowState low_state_ros;

        custom.low_udp.Recv();
        custom.low_udp.GetRecv(custom.low_state);

        low_state_ros = state2rosMsg(custom.low_state);

        pub_low->publish(low_state_ros);

        //printf("lowCmdCallback ending!\t%ld\n\n", ::low_count++);
    }

    bool safety_check(rclcpp::Time epoch)
    {
      if ((now().nanoseconds() - epoch.nanoseconds()) * 1e-9 > 1.0)
      {
        //RCLCPP_INFO(this->get_logger(), "Missing sensor update rate!");
        return false;
      }
      return true;
    }

    Custom custom;

    rclcpp::Subscription<unitree_msgs::msg::HighCmd>::SharedPtr cmd_sub_;
    rclcpp::Subscription<unitree_msgs::msg::LowCmd>::SharedPtr sub_low;

    rclcpp::Publisher<unitree_msgs::msg::HighState>::SharedPtr state_pub_;
    rclcpp::Publisher<unitree_msgs::msg::LowState>::SharedPtr pub_low;

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Time cmd_epoch_;

    double rate;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto unitree_interface = std::make_shared<UnitreeInterface>();

  rclcpp::spin(unitree_interface);

  rclcpp::shutdown();

  return 0;
}

