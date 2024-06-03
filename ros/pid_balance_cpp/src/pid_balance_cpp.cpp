#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <math.h>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_srvs/srv/set_bool.hpp"

#include "Eigen/Geometry"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"

#include "pid_balance_cpp/LowPassFilter.hpp"

using namespace std::chrono_literals;
using namespace std::chrono;
using namespace std;
using std::placeholders::_1;
using std::placeholders::_2;

/* This example creates a subclass of Node and uses std::bind() to register a
* member function as a callback from the timer. */

class PID_Balance : public rclcpp::Node
{
  public:
    PID_Balance()
    : Node("pid_balance_cpp"), count_(0)
    {
        this->declare_parameter("freq", 500.0);
        this->declare_parameter("wheels_left_cmd_topic", "wheels/left/torque");
        this->declare_parameter("wheels_right_cmd_topic", "wheels/right/torque");
        this->declare_parameter("wheels_state_topic", "wheels/state");
        this->declare_parameter("imu_topic", "bno055/imu");
        this->declare_parameter("cmd_vel_topic", "cmd_vel_gyrobro");
        this->declare_parameter("torq_max", 20.0);
        this->declare_parameter("Kt", 1.0);
        this->declare_parameter("Kp", 1.0);
        this->declare_parameter("Ki", 0.0);
        this->declare_parameter("Kd", 0.0);
        this->declare_parameter("Kp_vel", 0.0);
        this->declare_parameter("Ki_vel", 0.0);
        this->declare_parameter("Kd_vel", 0.0);
        this->declare_parameter("pitch_offset", 0.035);
        // this->declare_parameter("Kp_vel", 0.0);
        // this->declare_parameter("Kp_vel", 0.0);
        // this->declare_parameter("Kp_vel", 0.0);

        std::string wheels_left_cmd_topic = this->get_parameter("wheels_left_cmd_topic").get_parameter_value().get<std::string>();
        std::string wheels_right_cmd_topic = this->get_parameter("wheels_right_cmd_topic").get_parameter_value().get<std::string>();
        std::string wheels_state_topic = this->get_parameter("wheels_state_topic").get_parameter_value().get<std::string>();
        std::string imu_topic = this->get_parameter("imu_topic").get_parameter_value().get<std::string>();
        std::string cmd_vel_topic = this->get_parameter("cmd_vel_topic").get_parameter_value().get<std::string>();
        std::float_t freq = this->get_parameter("freq").get_parameter_value().get<std::float_t>();
        torq_max = this->get_parameter("torq_max").get_parameter_value().get<std::float_t>();
        check_params();

        Ts = 1e0/freq;
        auto timer_period = Ts * 1000ms;
        

        mode_srv = this->create_service<std_srvs::srv::SetBool>("gyrobro_mode", std::bind(&PID_Balance::mode_srv_callback, this, _1, _2));
        

        wheel_left_cmd_pub = this->create_publisher<std_msgs::msg::Float64>(wheels_left_cmd_topic, 10);
        wheel_right_cmd_pub = this->create_publisher<std_msgs::msg::Float64>(wheels_right_cmd_topic, 10);
        state_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("state", 10);

        imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(imu_topic, 10, std::bind(&PID_Balance::imu_callback, this, _1));
        cmd_vel_sub = this->create_subscription<geometry_msgs::msg::Twist>(cmd_vel_topic, 10, std::bind(&PID_Balance::cmd_vel_callback, this, _1));
        wheel_state_sub = this->create_subscription<sensor_msgs::msg::JointState>(wheels_state_topic, 10, std::bind(&PID_Balance::wheel_state_callback, this, _1));

        timer_ = this->create_wall_timer(timer_period, std::bind(&PID_Balance::timer_callback, this));

        first_imu_msg = true;
        pitch = 0;
        ref_pitch = 0;
        yaw = 0;
        first_yaw = 0;
        d_pitch = 0;
        d_yaw = 0;

        first_wheel_msg = true;
        first_wheel_angle[0] = 0;
        first_wheel_angle[1] = 0;
        wheel_angle[0] = 0;
        wheel_angle[1] = 0;
        wheel_speed[0] = 0;
        wheel_speed[1] = 0;

        phi = 0;
        pre_phi = 0;
        phi_tmp = 0;
        psi = 0;
        d_psi = 0;
        d_phi = 0;

        theta_l = 0;
        theta_r = 0;
        theta_l_tmp = 0;
        theta_r_tmp = 0;
        pre_theta_l = 0;
        pre_theta_r = 0;
        pre_theta = 0;
        theta = 0;
        d_theta = 0;
        i_theta = 0;
        d_theta_l = 0;
        d_theta_r = 0;
        pre_d_theta_l = 0;
        pre_d_theta_r = 0;

        ref_d_theta_l = 0;
        e_dtheta_l = 0;
        d_e_dtheta_l = 0;
        i_e_dtheta_l = 0;
        pre_e_dtheta_l = 0;
        u_l = 0;
        Kp_dtheta_l = 0;
        Ki_dtheta_l = 0;
        Kd_dtheta_l = 0;

        e = 0;
        d_e = 0;
        i_e = 0;
        pre_e = 0;
        u = 0;
        e_rvel = 0;
        d_e_rvel = 0;
        i_e_rvel = 0;
        pre_e_rvel = 0;
        ref_psi = 0;

        lpf_d_theta_l.reconfigureFilter(1.5, Ts);
        lpf_d_theta_r.reconfigureFilter(1.5, Ts);
        lpf_ref_vel.reconfigureFilter(2.0, Ts);

        x_real.resize(7);

        RCLCPP_INFO(this->get_logger(), "PID Balance C++ version started with frequency %6.1lf Hz", freq);
        RCLCPP_INFO(this->get_logger(), "Balance Control Constants:");
        RCLCPP_INFO(this->get_logger(), "  Kp: %8.1lf", Kp);
        RCLCPP_INFO(this->get_logger(), "  Ki: %8.1lf", Ki);
        RCLCPP_INFO(this->get_logger(), "  Kd: %8.1lf", Kd);
        RCLCPP_INFO(this->get_logger(), "Velocity Control Constants:");
        RCLCPP_INFO(this->get_logger(), "  Kp_vel: %4.1lf", Kp_vel);
        RCLCPP_INFO(this->get_logger(), "  Ki_vel: %4.1lf", Ki_vel);
        RCLCPP_INFO(this->get_logger(), "  Kd_vel: %4.1lf", Kd_vel);
    }

  private:
    void imu_callback(const sensor_msgs::msg::Imu & msg)
    {
      // Eigen::Quaternion<float> q(msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z);
      // //q.normalize();
      // Eigen::Vector3f euler = q.normalized().toRotationMatrix().eulerAngles(2, 1, 0);


      tf2::Quaternion q(msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w);
      tf2::Matrix3x3 m(q);
      double euler_x, euler_y, euler_z;
      m.getRPY(euler_x, euler_y, euler_z);
      

      if (first_imu_msg == true)
      {
        first_imu_msg = false;
        first_yaw = euler_z;
      }

      pitch = euler_y;
      yaw = euler_z - first_yaw;

      d_pitch = msg.angular_velocity.y;
      d_yaw = msg.angular_velocity.z;

    //   RCLCPP_INFO(this->get_logger(), "  y: %4.1lf", euler[1]);
    //   if (euler.y() < 0)
    //   {
    //     pitch = -euler.y();
    //   }
    //   else
    //   {
    //     pitch = -std::fmod((6.28 - euler.y()), 3.14);
    //   }
      
    }

    void cmd_vel_callback(const geometry_msgs::msg::Twist & msg)
    {
    //   RCLCPP_INFO(this->get_logger(), "cmd_vel heard: %4.1lf", msg.linear.x);
      ref_vel = lpf_ref_vel.update(msg.linear.x)*1.5;
      // ref_d_theta_l = lpf_ref_vel.update(msg.linear.x);
      ref_d_phi = msg.angular.z*2;
    }

    void wheel_state_callback(const sensor_msgs::msg::JointState & msg)
    {
    //   RCLCPP_INFO(this->get_logger(), "wheel_state heard: %4.1lf", msg.position[0]);
      if (first_wheel_msg == true)
      {
        first_wheel_angle[0] = msg.position[0];
        first_wheel_angle[1] = msg.position[1];
        first_wheel_msg = false;
      }
      wheel_angle[0] = float_t(msg.position[0] - first_wheel_angle[0]);
      wheel_angle[1] = -(msg.position[1] - first_wheel_angle[1]);
      wheel_speed[0] = msg.velocity[0];
      wheel_speed[1] = -msg.velocity[1];
    }

    void mode_srv_callback(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                            std::shared_ptr<std_srvs::srv::SetBool::Response> response)
    {
        if (request->data == true)
        {
            mode = true;
            RCLCPP_INFO(this->get_logger(), "Incoming request to start balance control");
        }
        else
        {
            mode = false;
            RCLCPP_INFO(this->get_logger(), "Incoming request to stop balance control");
        }
        // response->message = true;
        response->success = true;
    }

    float clip(float n, float lower, float upper) {
       return std::max(lower, std::min(n, upper));
    }

    void check_params()
    {
        pitch_offset = this->get_parameter("pitch_offset").get_parameter_value().get<std::float_t>();
        Kt = this->get_parameter("Kt").get_parameter_value().get<std::float_t>();
        Kp = this->get_parameter("Kp").get_parameter_value().get<std::float_t>();
        Ki = this->get_parameter("Ki").get_parameter_value().get<std::float_t>();
        Kd = this->get_parameter("Kd").get_parameter_value().get<std::float_t>();
        Kp_vel = this->get_parameter("Kp_vel").get_parameter_value().get<std::float_t>();
        Ki_vel = this->get_parameter("Ki_vel").get_parameter_value().get<std::float_t>();
        Kd_vel = this->get_parameter("Kd_vel").get_parameter_value().get<std::float_t>();
        // Kp_dtheta_l = this->get_parameter("Kp_dtheta_l").get_parameter_value().get<std::float_t>();
        // Ki_dtheta_l = this->get_parameter("Ki_dtheta_l").get_parameter_value().get<std::float_t>();
        // Kd_dtheta_l = this->get_parameter("Kd_dtheta_l").get_parameter_value().get<std::float_t>();
    }

    void get_states()
    {
      phi_tmp = fmod((2*M_PI - yaw - pre_phi), 2*M_PI);
      if (phi_tmp > M_PI)
        phi += (phi_tmp - 2*M_PI);
      else
        phi += phi_tmp;
      pre_phi = phi;

      psi = -pitch;
      d_psi = -d_pitch;
      d_phi = -d_yaw;

      theta_l_tmp = fmod((2*M_PI + wheel_angle[0] - pre_theta_l), 2*M_PI);
      if (theta_l_tmp > M_PI)
        theta_l += (theta_l_tmp - 2*M_PI);
      else
        theta_l += theta_l_tmp;
      pre_theta_l = theta_l;

      theta_r_tmp = fmod((2*M_PI + wheel_angle[1] - pre_theta_r), 2*M_PI);
      if (theta_r_tmp > M_PI)
        theta_r += (theta_r_tmp - 2*M_PI);
      else
        theta_r += theta_r_tmp;
      pre_theta_r = theta_r;

      
      // if (abs(pre_theta - (0.5 * (theta_l + theta_r))) < 0.5)
        theta = 0.5 * (theta_l + theta_r);
      pre_theta = theta;
       

      i_theta += theta * Ts;
      

      if (abs(pre_d_theta_l - wheel_speed[0]) < 4.0)
        d_theta_l = lpf_d_theta_l.update(wheel_speed[0]);
      pre_d_theta_l = wheel_speed[0];
      // }
      // else
      //   d_theta_l = lpf_d_theta_l.update(pre_d_theta_l);

      if (abs(pre_d_theta_r - wheel_speed[1]) < 4.0)
        d_theta_r = lpf_d_theta_r.update(wheel_speed[1]);
      pre_d_theta_r = wheel_speed[1];
      // }
      // else
      //   d_theta_r = lpf_d_theta_r.update(pre_d_theta_r);

      d_theta = 0.5 * (d_theta_l + d_theta_r);

      x_real[0] = i_theta;
      x_real[1] = theta;
      x_real[2] = psi;
      x_real[3] = d_theta;
      x_real[4] = d_psi;
      x_real[5] = phi;//wheel_speed[0];//
      x_real[6] = d_phi;//wheel_speed[1];//
    }

    void timer_callback()
    {
      // auto start = high_resolution_clock::now();

      auto left_torq_msg = std_msgs::msg::Float64();
      auto right_torq_msg = std_msgs::msg::Float64();
      auto state_msg = std_msgs::msg::Float64MultiArray();
      state_msg.data.resize(7);
      
      get_states();
      state_msg.data = x_real;

      if (mode == true and std::abs(pitch) < 0.45)
      {
        
        // -----------------------------------
        // PID for robot velocity control
        e_rvel = ref_vel - d_theta;
        d_e_rvel = (e_rvel - pre_e_rvel)/Ts;
        i_e_rvel += (e_rvel * Ts);
        i_e_rvel = clip(i_e_rvel, -5.0, 5.0);
        pre_e_rvel = e_rvel;
        ref_psi = -(Kp_vel * e_rvel + Kd_vel * d_e_rvel + Ki_vel * i_e_rvel);
        
        // -----------------------------------
        // PID for tilt angle control
        e = ref_psi - psi + pitch_offset;
        d_e = -d_psi;
        i_e += (e * Ts);
        i_e = clip(i_e, -5.0, 5.0);
        pre_e = e;

        u = Kp * e + Kd * d_e + Ki * i_e;
        // u *= Kt;
        u = clip(u, -torq_max, torq_max);
        // -----------------------------------
        // yaw velocity control
        u_d_phi = 0.9 * (ref_d_phi - d_phi);
        // -----------------------------------
        // PID for wheels velocity control
        // e_dtheta_l = ref_d_theta_l - d_theta_l;
        // d_e_dtheta_l = (e_dtheta_l - pre_e_dtheta_l)/Ts;
        // i_e_dtheta_l += (e_dtheta_l * Ts);
        // i_e_dtheta_l = clip(i_e_dtheta_l, -5.0, 5.0);
        // pre_e_dtheta_l = e_dtheta_l;
        // u_l = Kp_dtheta_l * e_dtheta_l + Ki_dtheta_l * i_e_dtheta_l + Kd_dtheta_l * d_e_dtheta_l;

        
      }
      else
      {
          u = 0.0;
          u_d_phi = 0.0;
      }

      left_torq_msg.data = u + u_d_phi;
      right_torq_msg.data = (-u + u_d_phi)*1.035;
      // left_torq_msg.data = u_l;
      // right_torq_msg.data = 0;

      // RCLCPP_INFO(this->get_logger(), "  psi: %6.1lf", pitch);
      // RCLCPP_INFO(this->get_logger(), "  u: %8.1lf", u);

    //   RCLCPP_INFO(this->get_logger(), "Publishing: '%s'", message.data.c_str());
      wheel_left_cmd_pub->publish(left_torq_msg);
      wheel_right_cmd_pub->publish(right_torq_msg);
      state_pub->publish(state_msg);

      check_params();

      // auto stop = high_resolution_clock::now();
      // auto duration = duration_cast<microseconds>(stop - start).count();

      // if (duration > 2000)
      //   RCLCPP_INFO(this->get_logger(), "  dt: %d us", duration);
    }
    
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr wheel_left_cmd_pub;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr wheel_right_cmd_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr state_pub;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr wheel_state_sub;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr mode_srv;
    size_t count_;

    std::float_t Ts;

    std::float_t torq_max;
    std::float_t Kt;
    std::float_t Kp;
    std::float_t Ki;
    std::float_t Kd;
    std::float_t Kp_vel;
    std::float_t Ki_vel;
    std::float_t Kd_vel;
    std::float_t pitch_offset;

    std::vector<double> x_real;
    std::float_t x_lkf[7];

    std::float_t pitch;
    std::float_t d_pitch;
    std::float_t ref_pitch;
    std::float_t ref_vel;
    std::float_t ref_d_phi;
    std::float_t yaw;
    std::float_t first_yaw;
    std::float_t d_yaw;
    std::float_t theta_l;
    std::float_t theta_r;
    std::float_t theta_l_tmp;
    std::float_t theta_r_tmp;
    std::float_t pre_theta_l;
    std::float_t pre_theta_r;
    std::float_t theta;
    std::float_t pre_theta;
    std::float_t d_theta;
    std::float_t d_theta_l;
    std::float_t d_theta_r;
    std::float_t d_theta_l_tmp;
    std::float_t d_theta_r_tmp;
    std::float_t pre_d_theta_l;
    std::float_t pre_d_theta_r;
    std::float_t i_theta;

    bool first_imu_msg;
    bool first_wheel_msg;

    std::float_t first_wheel_angle[2];
    std::float_t wheel_angle[2];
    std::float_t wheel_speed[2];

    std::float_t phi;
    std::float_t pre_phi;
    std::float_t phi_tmp;
    std::float_t d_phi;
    std::float_t d_psi;
    std::float_t psi;

    std::float_t e;
    std::float_t d_e;
    std::float_t i_e;
    std::float_t pre_e;
    std::float_t u;
    std::float_t e_rvel;
    std::float_t d_e_rvel;
    std::float_t i_e_rvel;
    std::float_t pre_e_rvel;
    std::float_t ref_psi;

    std::float_t ref_d_theta_l;
    std::float_t e_dtheta_l;
    std::float_t d_e_dtheta_l;
    std::float_t i_e_dtheta_l;
    std::float_t pre_e_dtheta_l;
    std::float_t u_l;
    std::float_t Kp_dtheta_l;
    std::float_t Ki_dtheta_l;
    std::float_t Kd_dtheta_l;

    std::float_t u_d_phi;

    std::int8_t mode;

    LowPassFilter lpf_d_theta_l;
    LowPassFilter lpf_d_theta_r;
    LowPassFilter lpf_ref_vel;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PID_Balance>());
  rclcpp::shutdown();
  return 0;
}