#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <math.h>
#include <iostream>

#include "pid_balance_cpp/pid_balance_cpp.hpp"

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_srvs/srv/set_bool.hpp"

#include "Eigen/Dense"
#include "Eigen/Core"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"


// #include "LowPassFilter.hpp"
// #include "LinearKalmanFilter.hpp"
// #include "GyrobroDynamics.hpp"
// #include "vbmath.hpp"

using namespace std::chrono_literals;
using namespace std::chrono;
using namespace std;
using namespace Eigen;
using std::placeholders::_1;
using std::placeholders::_2;


namespace pid_balance_cpp
{
    PID_Balance::PID_Balance(const rclcpp::NodeOptions & options)
    : Node("pid_balance_cpp", options), count_(0)
    {
        this->declare_parameter("freq", 500.0);
        this->declare_parameter("wheels_left_cmd_topic", "wheels/left/torque");
        this->declare_parameter("wheels_right_cmd_topic", "wheels/right/torque");
        this->declare_parameter("wheels_state_topic", "wheels/state");
        this->declare_parameter("imu_topic", "bno055/imu");
        this->declare_parameter("cmd_vel_topic", "cmd_vel_gyrobro");
        this->declare_parameter("state_estimation", "none");
        this->declare_parameter("Kp", 1.0);
        this->declare_parameter("Ki", 0.0);
        this->declare_parameter("Kd", 0.0);
        this->declare_parameter("Kp_vel", 0.0);
        this->declare_parameter("Ki_vel", 0.0);
        this->declare_parameter("Kd_vel", 0.0);
        this->declare_parameter("Kp_phi", 0.0);
        this->declare_parameter("Ki_phi", 0.0);
        this->declare_parameter("pitch_offset", 0.035);
        this->declare_parameter("x0_lkf", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("P0_lkf", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("sigma_lkf", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("Q_lkf", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("x0_ekf", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("P0_ekf", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("sigma_ekf", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("Q_ekf", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("x0_ukf", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("P0_ukf", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("sigma_ukf", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("Q_ukf", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("gain", 0.0);
        this->declare_parameter("offset", 0.0);
        // physical parameters
        this->declare_parameter("g", 9.81);
        this->declare_parameter("m", 0.977);
        this->declare_parameter("hw", 0.045);
        this->declare_parameter("R", 0.0795);
        this->declare_parameter("M", 4.414);
        this->declare_parameter("W", 0.37);
        this->declare_parameter("D", 0.09);
        this->declare_parameter("h", 0.4);
        this->declare_parameter("fm", 0.0022);
        this->declare_parameter("fw", 0.0063);
        this->declare_parameter("Mstator", 0.548);
        this->declare_parameter("R_stator", 0.0493);
        this->declare_parameter("hw_stator", 0.0);
        this->declare_parameter("Jm", 0.00001);
        this->declare_parameter("Rm", 0.4);
        this->declare_parameter("n", 1.0);
        this->declare_parameter("Kt", 1.0);
        this->declare_parameter("Kb", 1.0);
        this->declare_parameter("torq_max", 3.0);

        this->declare_parameter("lpf_theta_cutoff", 500.0);
        this->declare_parameter("lpf_i_theta_cutoff", 500.0);
        this->declare_parameter("lpf_d_theta_cutoff", 500.0);
        this->declare_parameter("lpf_psi_cutoff", 500.0);
        this->declare_parameter("lpf_d_psi_cutoff", 500.0);
        this->declare_parameter("lpf_phi_cutoff", 500.0);
        this->declare_parameter("lpf_d_phi_cutoff", 500.0);

        std::string wheels_left_cmd_topic = this->get_parameter("wheels_left_cmd_topic").get_parameter_value().get<std::string>();
        std::string wheels_right_cmd_topic = this->get_parameter("wheels_right_cmd_topic").get_parameter_value().get<std::string>();
        std::string wheels_state_topic = this->get_parameter("wheels_state_topic").get_parameter_value().get<std::string>();
        std::string imu_topic = this->get_parameter("imu_topic").get_parameter_value().get<std::string>();
        std::string cmd_vel_topic = this->get_parameter("cmd_vel_topic").get_parameter_value().get<std::string>();
        std::float_t freq = this->get_parameter("freq").get_parameter_value().get<std::float_t>();
        state_estimation = this->get_parameter("state_estimation").get_parameter_value().get<std::string>();

        std::vector<double> x0_lkf_ = this->get_parameter("x0_lkf").as_double_array();//{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};//
        std::vector<double> P0_lkf_ = this->get_parameter("P0_lkf").as_double_array();//{0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1};//
        std::vector<double> sigma_lkf_ = this->get_parameter("sigma_lkf").as_double_array();//{1.0, 0.1, 0.1, 0.05, 0.1, 0.02};//
        std::vector<double> Q_lkf_ = this->get_parameter("Q_lkf").as_double_array();//{0.3, 0.1, 50.0, 1000.0, 500.0, 0.1, 1.0};//
        std::vector<double> x0_ekf_ = this->get_parameter("x0_ekf").as_double_array();//{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};//
        std::vector<double> P0_ekf_ = this->get_parameter("P0_ekf").as_double_array();//{0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1};//
        std::vector<double> sigma_ekf_ = this->get_parameter("sigma_ekf").as_double_array();//{1.0, 0.1, 0.1, 0.05, 0.1, 0.02};//
        std::vector<double> Q_ekf_ = this->get_parameter("Q_ekf").as_double_array();//{0.3, 0.1, 50.0, 1000.0, 500.0, 0.1, 1.0};//
        std::vector<double> x0_ukf_ = this->get_parameter("x0_ukf").as_double_array();//{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};//
        std::vector<double> P0_ukf_ = this->get_parameter("P0_ukf").as_double_array();//{0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1};//
        std::vector<double> sigma_ukf_ = this->get_parameter("sigma_ukf").as_double_array();//{1.0, 0.1, 0.1, 0.05, 0.1, 0.02};//
        std::vector<double> Q_ukf_ = this->get_parameter("Q_ukf").as_double_array();//{0.3, 0.1, 50.0, 1000.0, 500.0, 0.1, 1.0};//

        gain = this->get_parameter("gain").get_parameter_value().get<std::float_t>();
        offset = this->get_parameter("offset").get_parameter_value().get<std::float_t>();

        std::float_t g = this->get_parameter("g").get_parameter_value().get<std::float_t>();
        std::float_t m = this->get_parameter("m").get_parameter_value().get<std::float_t>();
        std::float_t hw = this->get_parameter("hw").get_parameter_value().get<std::float_t>();
        std::float_t R = this->get_parameter("R").get_parameter_value().get<std::float_t>();
        std::float_t M = this->get_parameter("M").get_parameter_value().get<std::float_t>();
        std::float_t W = this->get_parameter("W").get_parameter_value().get<std::float_t>();
        std::float_t D = this->get_parameter("D").get_parameter_value().get<std::float_t>();
        std::float_t h = this->get_parameter("h").get_parameter_value().get<std::float_t>();
        std::float_t fm = this->get_parameter("fm").get_parameter_value().get<std::float_t>();
        std::float_t fw = this->get_parameter("fw").get_parameter_value().get<std::float_t>();
        std::float_t M_stator = this->get_parameter("Mstator").get_parameter_value().get<std::float_t>();
        std::float_t R_stator = this->get_parameter("R_stator").get_parameter_value().get<std::float_t>();
        std::float_t hw_stator = this->get_parameter("hw_stator").get_parameter_value().get<std::float_t>();
        std::float_t Jm = this->get_parameter("Jm").get_parameter_value().get<std::float_t>();
        std::float_t Rm = this->get_parameter("Rm").get_parameter_value().get<std::float_t>();
        std::float_t n = this->get_parameter("n").get_parameter_value().get<std::float_t>();
        torq_max = this->get_parameter("torq_max").get_parameter_value().get<std::float_t>();

        lpf_theta_cutoff = this->get_parameter("lpf_theta_cutoff").get_parameter_value().get<std::float_t>();
        lpf_i_theta_cutoff = this->get_parameter("lpf_i_theta_cutoff").get_parameter_value().get<std::float_t>();
        lpf_d_theta_cutoff = this->get_parameter("lpf_d_theta_cutoff").get_parameter_value().get<std::float_t>();
        lpf_psi_cutoff = this->get_parameter("lpf_psi_cutoff").get_parameter_value().get<std::float_t>();
        lpf_d_psi_cutoff = this->get_parameter("lpf_d_psi_cutoff").get_parameter_value().get<std::float_t>();
        lpf_phi_cutoff = this->get_parameter("lpf_phi_cutoff").get_parameter_value().get<std::float_t>();
        lpf_d_phi_cutoff = this->get_parameter("lpf_d_phi_cutoff").get_parameter_value().get<std::float_t>();

        check_params();

        Ts = 1e0/freq;
        auto timer_period = Ts * 1000ms;

        mode_srv = this->create_service<std_srvs::srv::SetBool>("gyrobro_mode", std::bind(&PID_Balance::mode_srv_callback, this, _1, _2));

        wheel_left_cmd_pub = this->create_publisher<std_msgs::msg::Float64>(wheels_left_cmd_topic, 1);
        wheel_right_cmd_pub = this->create_publisher<std_msgs::msg::Float64>(wheels_right_cmd_topic, 1);
        state_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("state", 10);
        kf_state_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("filtered_state", 10);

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
        ref_theta = 0;
        ref_phi = 0;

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
        ref_d_phi = 0;

        // Low Pass Filters initialization
        // lpf_d_theta_l.reconfigureFilter(Ts, 2.5);
        // lpf_d_theta_r.reconfigureFilter(Ts, 1.5);
        lpf_i_theta.reconfigureFilter(Ts, lpf_i_theta_cutoff);
        lpf_d_theta.reconfigureFilter(Ts, lpf_d_theta_cutoff);
        lpf_theta.reconfigureFilter(Ts, lpf_theta_cutoff);
        lpf_psi.reconfigureFilter(Ts, lpf_psi_cutoff);
        lpf_d_psi.reconfigureFilter(Ts, lpf_d_psi_cutoff);
        lpf_phi.reconfigureFilter(Ts, lpf_phi_cutoff);
        lpf_d_phi.reconfigureFilter(Ts, lpf_d_phi_cutoff);
        lpf_ref_vel.reconfigureFilter(Ts, 20.0);

        x_real.resize(7);

        mode = false;

        // Kalman Filters Initialization
        dim_x = 7;
        dim_u = 2;
        dim_z = 6;

        Eigen::Map<Eigen::VectorXd> v1_lkf(sigma_lkf_.data(), sigma_lkf_.size());
        Eigen::Map<Eigen::VectorXd> v2_lkf(Q_lkf_.data(), Q_lkf_.size());
        Eigen::Map<Eigen::VectorXd> v3_lkf(P0_lkf_.data(), P0_lkf_.size());
        Eigen::Map<Eigen::VectorXd> v1_ekf(sigma_ekf_.data(), sigma_ekf_.size());
        Eigen::Map<Eigen::VectorXd> v2_ekf(Q_ekf_.data(), Q_ekf_.size());
        Eigen::Map<Eigen::VectorXd> v3_ekf(P0_ekf_.data(), P0_ekf_.size());
        Eigen::Map<Eigen::VectorXd> v1_ukf(sigma_ukf_.data(), sigma_ukf_.size());
        Eigen::Map<Eigen::VectorXd> v2_ukf(Q_ukf_.data(), Q_ukf_.size());
        Eigen::Map<Eigen::VectorXd> v3_ukf(P0_ukf_.data(), P0_ukf_.size());

        MatrixXd AA;
        MatrixXd BB;
        MatrixXd CC;
        MatrixXd H_lkf(dim_z, dim_x);
        MatrixXd Q_lkf(dim_x, dim_x);
        MatrixXd R_lkf(dim_z, dim_z);
        MatrixXd P0_lkf(dim_x, dim_x);
        MatrixXd H_ekf(dim_z, dim_x);
        MatrixXd Q_ekf(dim_x, dim_x);
        MatrixXd R_ekf(dim_z, dim_z);
        MatrixXd P0_ekf(dim_x, dim_x);
        MatrixXd H_ukf(dim_z, dim_x);
        MatrixXd Q_ukf(dim_x, dim_x);
        MatrixXd R_ukf(dim_z, dim_z);
        MatrixXd P0_ukf(dim_x, dim_x);
        x_kf.resize(dim_x);
        u_kf.resize(dim_u);
        z_kf.resize(dim_z);
        u_kf.setZero();
        MatrixXd F_lkf(dim_x, dim_x);
        MatrixXd G_lkf(dim_x, dim_u);
        // MatrixXd F_ekf(dim_x, dim_x);
        // MatrixXd G_ekf(dim_x, dim_u);
        // MatrixXd F_ukf(dim_x, dim_x);
        // MatrixXd G_ukf(dim_x, dim_u);

        // GyrobroDynamics dyn(Ts);
        dyn.set_timestep(Ts);
        dyn.set_physical_params(g, m, hw, R, M, W, D, h, fm, fw, M_stator, R_stator, hw_stator, Rm, Jm, Kt, Kb, n);
        dyn.ss_model(AA, BB, CC);
        auto [Ad, Bd] = ss::c2d(AA, BB, Ts);

        R_lkf = v1_lkf.array().matrix().asDiagonal();
        R_ekf = v1_ekf.array().matrix().asDiagonal();
        R_ukf = v1_ukf.array().matrix().asDiagonal();

        Q_lkf = v2_lkf.array().matrix().asDiagonal();
        Q_lkf(0,1) = pow(Ts,3)/2;
        Q_lkf(0,3) = pow(Ts,2)/2;
        Q_lkf(1,0) = pow(Ts,3)/2;
        Q_lkf(1,3) = Ts;
        Q_lkf(2,4) = Ts;
        Q_lkf(3,0) = pow(Ts,2)/2;
        Q_lkf(3,1) = Ts;
        Q_lkf(4,2) = Ts;
        Q_lkf(5,6) = Ts;
        Q_lkf(6,5) = Ts;
        Q_ekf = v2_ekf.array().matrix().asDiagonal();
        Q_ekf(0,1) = pow(Ts,3)/2;
        Q_ekf(0,3) = pow(Ts,2)/2;
        Q_ekf(1,0) = pow(Ts,3)/2;
        Q_ekf(1,3) = Ts;
        Q_ekf(2,4) = Ts;
        Q_ekf(3,0) = pow(Ts,2)/2;
        Q_ekf(3,1) = Ts;
        Q_ekf(4,2) = Ts;
        Q_ekf(5,6) = Ts;
        Q_ekf(6,5) = Ts;
        Q_ukf = v2_ukf.array().matrix().asDiagonal();
        Q_ukf(0,1) = pow(Ts,3)/2;
        Q_ukf(0,3) = pow(Ts,2)/2;
        Q_ukf(1,0) = pow(Ts,3)/2;
        Q_ukf(1,3) = Ts;
        Q_ukf(2,4) = Ts;
        Q_ukf(3,0) = pow(Ts,2)/2;
        Q_ukf(3,1) = Ts;
        Q_ukf(4,2) = Ts;
        Q_ukf(5,6) = Ts;
        Q_ukf(6,5) = Ts;

        P0_lkf = v3_lkf.array().matrix().asDiagonal();
        P0_ekf = v3_ekf.array().matrix().asDiagonal();
        P0_ukf = v3_ukf.array().matrix().asDiagonal();

        x_kf.setZero();

        F_lkf = Ad;
        G_lkf = Bd;
        H_lkf = CC;
        H_ekf = CC;
        H_ukf = CC;
        // cout << H_ekf << endl;

        if (state_estimation == "lkf")
        {
          // Linear Kalman Filter
          lkf.set_params(F_lkf, G_lkf, H_lkf, Q_lkf, R_lkf);
          lkf.set_initial_estimate(x_kf, P0_lkf);

        }
        else if (state_estimation == "ekf")
        {
          // Extended Kalman Filter
          // dyn_ekf.set_timestep(Ts);
          // dyn_ekf.set_physical_params(g, m, hw, R, M, W, D, h, fm, fw, M_stator, R_stator, hw_stator, Rm, Jm, Kt, Kb, n);
          ekf.set_params(H_ekf, Q_ekf, R_ekf);
          // ekf.set_dynamics(dyn_ekf);
          ekf.set_initial_estimate(x_kf, P0_ekf);
        }
        else if (state_estimation == "ukf")
        {
          // Unscented Kalman Filter
          float kappa_ukf = 0;
          float alpha_ukf = 0.1;
          float beta_ukf = 2;
          ukf.set_params(H_ukf, Q_ukf, R_ukf, kappa_ukf, alpha_ukf, beta_ukf);
          // ukf.set_dynamics(dyn);
          ukf.set_initial_estimate(x_kf, P0_ukf);
        }
        //----------------------------------

        RCLCPP_INFO(this->get_logger(), "PID Balance C++ version started with frequency %6.1lf Hz", freq);
        RCLCPP_INFO(this->get_logger(), "Balance Control Constants:");
        RCLCPP_INFO(this->get_logger(), "  Kp: %8.1lf", Kp);
        RCLCPP_INFO(this->get_logger(), "  Ki: %8.1lf", Ki);
        RCLCPP_INFO(this->get_logger(), "  Kd: %8.1lf", Kd);
        RCLCPP_INFO(this->get_logger(), "Velocity Control Constants:");
        RCLCPP_INFO(this->get_logger(), "  Kp_vel: %4.4lf", Kp_vel);
        RCLCPP_INFO(this->get_logger(), "  Ki_vel: %4.4lf", Ki_vel);
        RCLCPP_INFO(this->get_logger(), "  Kd_vel: %4.4lf", Kd_vel);
        if (state_estimation == "lkf")
        {
        cout << "Linear Kalman Filter Params:" << endl;
        cout << "  R: [" << v1_lkf.transpose() << "]" << endl;
        cout << "  Q: [" << v2_lkf.transpose() << "]" << endl;
        }
        else if (state_estimation == "ekf")
        {
        cout << "Extended Kalman Filter Params:" << endl;
        cout << "  R: [" << v1_ekf.transpose() << "]" << endl;
        cout << "  Q: [" << v2_ekf.transpose() << "]" << endl;
        }
        else if (state_estimation == "ukf")
        {
        cout << "Unscented Kalman Filter Params:" << endl;
        cout << "  R: [" << v1_ekf.transpose() << "]" << endl;
        cout << "  Q: [" << v2_ekf.transpose() << "]" << endl;
        }
        else if (state_estimation == "none")
        {
          cout << "No state estimation" << endl;
        }
        cout << "Friction compensator parameters:" << endl;
        cout << "  Gain: " << gain << endl;
        cout << "  Offset: " << offset << endl;
    }

    void PID_Balance::imu_callback(const sensor_msgs::msg::Imu & msg)
    {
      tf2::Quaternion q(msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w);
      tf2::Matrix3x3 m(q);
      double euler_x, euler_y, euler_z;
      m.getRPY(euler_y, euler_x, euler_z);


      if (first_imu_msg == true)
      {
        first_imu_msg = false;
        first_yaw = euler_z;
      }

      pitch = euler_y+1.5708;
      yaw = euler_z - first_yaw;

      d_pitch = msg.angular_velocity.x;
      d_yaw = msg.angular_velocity.y;
    }

    void PID_Balance::cmd_vel_callback(const geometry_msgs::msg::Twist & msg)
    {
      ref_vel = lpf_ref_vel.update(msg.linear.x)*2.0;
      ref_d_phi = msg.angular.z*2;
    }

    void PID_Balance::wheel_state_callback(const sensor_msgs::msg::JointState & msg)
    {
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

    void PID_Balance::mode_srv_callback(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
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
        response->success = true;
    }

    // float PID_Balance::clip(float n, float lower, float upper)
    // {
    //    return std::max(lower, std::min(n, upper));
    // }

    void PID_Balance::check_params()
    {
        pitch_offset = this->get_parameter("pitch_offset").get_parameter_value().get<std::float_t>();
        Kt = this->get_parameter("Kt").get_parameter_value().get<std::float_t>();
        Kb = this->get_parameter("Kb").get_parameter_value().get<std::float_t>();
        Kp = this->get_parameter("Kp").get_parameter_value().get<std::float_t>();
        Ki = this->get_parameter("Ki").get_parameter_value().get<std::float_t>();
        Kd = this->get_parameter("Kd").get_parameter_value().get<std::float_t>();
        Kp_vel = this->get_parameter("Kp_vel").get_parameter_value().get<std::float_t>();
        Ki_vel = this->get_parameter("Ki_vel").get_parameter_value().get<std::float_t>();
        Kd_vel = this->get_parameter("Kd_vel").get_parameter_value().get<std::float_t>();
        Kp_phi = this->get_parameter("Kp_phi").get_parameter_value().get<std::float_t>();
        Ki_phi = this->get_parameter("Ki_phi").get_parameter_value().get<std::float_t>();
    }

    void PID_Balance::get_states()
    {
      // get phi
      phi_tmp = fmod((2*M_PI - yaw - pre_phi), 2*M_PI);
    //   if (phi_tmp < -1)
    //         cout << phi_tmp << endl;
      if (phi_tmp > M_PI)
      {
        phi += (phi_tmp - 2*M_PI);
      }
      else if (phi_tmp < -M_PI)
        phi += (phi_tmp + 2*M_PI);
      else
        phi += phi_tmp;
      pre_phi = phi;

      // get psi, d_psi and d_phi
      psi = pitch;
      d_psi = d_pitch;
      d_phi = d_yaw;

      // get theta_l
      theta_l_tmp = fmod((2*M_PI + wheel_angle[0] - pre_theta_l), 2*M_PI);
      if (theta_l_tmp > M_PI)
          theta_l += (theta_l_tmp - 2*M_PI);
      else
          theta_l += theta_l_tmp;
      pre_theta_l = theta_l;

      // get theta_r
      theta_r_tmp = fmod((2*M_PI + wheel_angle[1] - pre_theta_r), 2*M_PI);
      if (theta_r_tmp > M_PI)
          theta_r += (theta_r_tmp - 2*M_PI);
      else
          theta_r += theta_r_tmp;
      pre_theta_r = theta_r;

      // get theta, d_theta and i_theta
      theta = 0.5 * (theta_l + theta_r);// + psi;
      i_theta += theta * Ts;
      d_theta = 0.5 * (wheel_speed[0] + wheel_speed[1]);// + d_psi;
      // d_theta = lpf_d_theta_l.update(d_theta);

        // low pass filtering
    //   i_theta = lpf_i_theta.update(i_theta);
    //   theta = lpf_theta.update(theta);
    //   psi = lpf_psi.update(psi);
    //   d_theta = lpf_d_theta.update(d_theta);
    //   d_psi = lpf_d_psi.update(d_psi);
    //   phi = lpf_phi.update(phi);
    //   d_phi = lpf_d_phi.update(d_phi);
      // form state vector
      x_real[0] = i_theta;
      x_real[1] = theta;
      x_real[2] = psi;
      x_real[3] = d_theta;
      x_real[4] = d_psi;
      x_real[5] = phi;
      x_real[6] = d_phi;

    }

    void PID_Balance::timer_callback()
    {

      auto start = high_resolution_clock::now();

      auto state_msg = std_msgs::msg::Float64MultiArray();
      state_msg.data.resize(7);
      get_states();
      state_msg.data = x_real;

      auto kf_state_msg = std_msgs::msg::Float64MultiArray();
      z_kf.setZero();
      z_kf << theta, psi, d_theta, d_psi, phi, d_phi;

      if (state_estimation == "lkf")
        x_kf = lkf.step(u_kf, z_kf);
      else if (state_estimation == "ekf")
        x_kf = ekf.step(dyn, u_kf, z_kf);
      else if (state_estimation == "ukf")
        x_kf = ukf.step(dyn, u_kf, z_kf);

      x_kf[0] = lpf_i_theta.update(x_kf[0]);
      x_kf[1] = lpf_theta.update(x_kf[1]);
      x_kf[2] = lpf_psi.update(x_kf[2]);
      x_kf[3] = lpf_d_theta.update(x_kf[3]);
      x_kf[4] = lpf_d_psi.update(x_kf[4]);
      x_kf[5] = lpf_phi.update(x_kf[5]);
      x_kf[6] = lpf_d_phi.update(x_kf[6]);

        if (state_estimation != "none")
        {
            i_theta = x_kf[0];
            theta = x_kf[1];
            psi = x_kf[2];
            d_theta = x_kf[3];
            d_psi = x_kf[4];
            phi = x_kf[5];
            d_phi = x_kf[6];
        }

      for (int i=0; i<7; i++)
          kf_state_msg.data.push_back(x_kf(i));

      if (mode == true and std::abs(pitch) < 0.5)
      {
        // form reference vector
        // ref_theta += (ref_vel * Ts);
        ref_phi += (ref_d_phi * Ts);

        // -----------------------------------
        // PID for robot velocity control
        e_rvel = ref_vel - d_theta;
        d_e_rvel = (e_rvel - pre_e_rvel)/Ts;
        if (abs(ref_psi) < 0.3)
            i_e_rvel += (e_rvel * Ts);
            // i_e_rvel = ref_theta - theta;
        i_e_rvel = vbmath::clip(i_e_rvel, float_t(-0.3), float_t(0.3));
        pre_e_rvel = e_rvel;
        ref_psi = -(Kp_vel * e_rvel + Kd_vel * d_e_rvel + Ki_vel * i_e_rvel);
        // ref_psi = 0;
        // -----------------------------------
        // PID for tilt angle control
        e = ref_psi - psi + pitch_offset;
        d_e = -d_psi;
        if (abs(u) < torq_max)
            i_e += (e * Ts);
        i_e = vbmath::clip(i_e, float_t(-5.0), float_t(5.0));
        pre_e = e;

        u = Kp * e + Kd * d_e + Ki * i_e;
        u = vbmath::clip(u, float_t(-torq_max), float_t(torq_max));
        // -----------------------------------
        // PI for yaw velocity control
        u_d_phi = Kp_phi * (ref_d_phi - d_phi) + Ki_phi * (ref_phi - phi);
        // u_d_phi = 0;
      }
      else
      {
            u = 0.0;
            u_d_phi = 0.0;
      }

        left_torq_msg.data = vbmath::fric_comp((float)((u + u_d_phi)*1.01), (float)(gain), (float)(offset));
        right_torq_msg.data = vbmath::fric_comp((float)(-u + u_d_phi), (float)(gain), (float)(offset));

        u_kf.setZero();
        u_kf << -left_torq_msg.data, -right_torq_msg.data;

        wheel_left_cmd_pub->publish(left_torq_msg);
        wheel_right_cmd_pub->publish(right_torq_msg);
        state_pub->publish(state_msg);
        kf_state_pub->publish(kf_state_msg);

        check_params();

        // auto stop = high_resolution_clock::now();
        // auto duration = duration_cast<microseconds>(stop - start).count();
        auto duration = duration_cast<microseconds>(start - prev_time).count();

        if (duration > 200000)
            RCLCPP_INFO(this->get_logger(), "  dt: %ld us", duration);

        prev_time = start;
    }

}

int main(int argc, char * argv[])
{

    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    // rclcpp::Logger logger = rclcpp::get_logger("compositor");

    // rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);

    //
    // auto bridge_loader = std::make_unique<class_loader::ClassLoader>("/home/pi/control/install/cyphal_bridge/lib/libtranslator_node.so");
    // auto classes = bridge_loader->getAvailableClasses<rclcpp_components::NodeFactory>();
    // std::vector<rclcpp_components::NodeInstanceWrapper> node_wrappers;
    //
    // for (auto loaded_class : classes) {
    //     cout << "2" << endl;
    //     RCLCPP_INFO(logger, "Instantiate class %s", loaded_class.c_str());
    //     auto node_factory = bridge_loader->createInstance<rclcpp_components::NodeFactory>(loaded_class);
    //     auto wrapper = node_factory->create_node_instance(options);
    //     auto node = wrapper.get_node_base_interface();
    //     node_wrappers.push_back(wrapper);
    //     exec.add_node(node);
    // }

    // auto pid = std::make_shared<pid_balance_cpp::PID_Balance>(options);
    // exec.add_node(pid);

    // exec.spin();

    // // Завершаем CyphalBridge:BridgeNode
    // for (auto wrapper : node_wrappers) {
    //     exec.remove_node(wrapper.get_node_base_interface());
    // }
    // node_wrappers.clear();

    rclcpp::spin(std::make_shared<pid_balance_cpp::PID_Balance>(options));
    rclcpp::shutdown();
    return 0;
}


#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(pid_balance_cpp::PID_Balance)
