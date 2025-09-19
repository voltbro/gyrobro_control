#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <math.h>
#include <iostream>

#include "rl_balance_cpp/rl_balance_cpp.hpp"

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
// using namespace std;
using namespace Eigen;
using std::placeholders::_1;
using std::placeholders::_2;

// Global constants instead of #define
#define NUM_SINGLE_OBS  9       // One stack of observations
#define NUM_FRAME_STACKS 10     // History length
#define NUM_ACTIONS 2           // Number of actions
#define DECIMATION 4            // Physics steps per control step
#define ACTION_SCALE 2.0 //2.0 //         // Scale for policy output
#define MAX_ITR 1e5             // Maximum iterations

// Observation scaling factors
double dof_pos = 1.0 / 6.0;
double dof_vel = 0.05f;
double base_ang = 2.5f;

#define LEFT_WHEEL 0
#define RIGHT_WHEEL 1


namespace rl_balance_cpp
{
    RL_Balance::RL_Balance(const rclcpp::NodeOptions & options)
    : Node("rl_balance_cpp", options), count_(0)
    {
        this->declare_parameter("freq", 500.0);
        this->declare_parameter("wheels_left_cmd_topic", "wheels/left/torque");
        this->declare_parameter("wheels_right_cmd_topic", "wheels/right/torque");
        this->declare_parameter("wheels_state_topic", "wheels/state");
        this->declare_parameter("imu_topic", "bhi360/imu");
        this->declare_parameter("cmd_vel_topic", "cmd_vel_gyrobro");
        this->declare_parameter("state_estimation", "ekf");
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

        mode_srv = this->create_service<std_srvs::srv::SetBool>("gyrobro_mode", std::bind(&RL_Balance::mode_srv_callback, this, _1, _2));

        wheel_left_cmd_pub = this->create_publisher<std_msgs::msg::Float64>(wheels_left_cmd_topic, 1);
        wheel_right_cmd_pub = this->create_publisher<std_msgs::msg::Float64>(wheels_right_cmd_topic, 1);
        state_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("raw_state", 10);
        kf_state_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("filtered_state", 10);

        imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(imu_topic, 10, std::bind(&RL_Balance::imu_callback, this, _1));
        cmd_vel_sub = this->create_subscription<geometry_msgs::msg::Twist>(cmd_vel_topic, 10, std::bind(&RL_Balance::cmd_vel_callback, this, _1));
        wheel_state_sub = this->create_subscription<sensor_msgs::msg::JointState>(wheels_state_topic, 10, std::bind(&RL_Balance::wheel_state_callback, this, _1));

        timer_ = this->create_wall_timer(timer_period, std::bind(&RL_Balance::timer_callback, this));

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

        ref_psi = 0;
        ref_d_phi = 0;

        // Low Pass Filters initialization
        lpf_i_theta.reconfigureFilter(Ts, lpf_i_theta_cutoff);
        lpf_d_theta.reconfigureFilter(Ts, lpf_d_theta_cutoff);
        lpf_theta.reconfigureFilter(Ts, lpf_theta_cutoff);
        lpf_psi.reconfigureFilter(Ts, lpf_psi_cutoff);
        lpf_d_psi.reconfigureFilter(Ts, lpf_d_psi_cutoff);
        lpf_phi.reconfigureFilter(Ts, lpf_phi_cutoff);
        lpf_d_phi.reconfigureFilter(Ts, lpf_d_phi_cutoff);
        lpf_ref_vel.reconfigureFilter(Ts, 5.0);

        x_real.resize(7);

        mode = false;
        stand_up = false;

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

        if (state_estimation == "lkf")
        {
          // Linear Kalman Filter
          lkf.set_params(F_lkf, G_lkf, H_lkf, Q_lkf, R_lkf);
          lkf.set_initial_estimate(x_kf, P0_lkf);

        }
        else if (state_estimation == "ekf")
        {
          // Extended Kalman Filter
          ekf.set_params(H_ekf, Q_ekf, R_ekf);
          ekf.set_initial_estimate(x_kf, P0_ekf);
        }
        else if (state_estimation == "ukf")
        {
          // Unscented Kalman Filter
          float kappa_ukf = 0;
          float alpha_ukf = 0.1;
          float beta_ukf = 2;
          ukf.set_params(H_ukf, Q_ukf, R_ukf, kappa_ukf, alpha_ukf, beta_ukf);
          ukf.set_initial_estimate(x_kf, P0_ukf);
        }

        // RL Controller Initialization
        u.resize(dim_u);
        pre_u.resize(dim_u);
        ref_x.resize(dim_x);
        cur_x.resize(dim_x);
        cur_x.setZero();
        obs_vec.resize(8);
        for (int i = 0; i < NUM_FRAME_STACKS; ++i) {
            obs_buf_history.push_back(torch::zeros({1, NUM_SINGLE_OBS}, torch::kFloat32));
        }
        action_ = torch::zeros({1, NUM_ACTIONS}, torch::kFloat32);
        torque_ = torch::zeros({1, NUM_ACTIONS}, torch::kFloat32);

        torch::Device device(torch::kCPU);

        // Build path to the JIT policy file
        std::string root = std::filesystem::path(__FILE__).parent_path().parent_path();
        std::string policy_path = root + "/JIT_POLICY/IUST_jit_policy.pt";

        // Load JIT policy
        std::cout << "Loading jit model from: " << policy_path << std::endl;
        policy = torch::jit::load(policy_path);
        policy.to(device);


        //----------------------------------

        RCLCPP_INFO(this->get_logger(), "RL Balance C++ version started with frequency %6.1lf Hz", freq);
        // cout << "RL Controller Parameters:" << endl;
        // cout << "  Q: [" << v1_lqr.transpose() << "]" << endl;
        // cout << "  R: [" << R_lqr(0,0) << "]" << endl;
        // IOFormat fmt(4, 0, " ", "\n", "", "");
        // cout << "  K: [" << K_lqr.row(0).format(fmt) << "]" << endl;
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

    void RL_Balance::imu_callback(const sensor_msgs::msg::Imu & msg)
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
      d_yaw = -msg.angular_velocity.y;
    }

    void RL_Balance::cmd_vel_callback(const geometry_msgs::msg::Twist & msg)
    {
    //   ref_vel = lpf_ref_vel.update(msg.linear.x)*1.0;
        if (abs(msg.linear.x) < 3.0)
            ref_vel = msg.linear.x * 0.8;
        else if (abs(msg.linear.x) > 3.0 && abs(msg.linear.x) < 8.0)
            ref_vel = msg.linear.x * 0.72;
        else if (abs(msg.linear.x) > 8.0)
            ref_vel = msg.linear.x * 0.67;
      ref_d_phi = msg.angular.z;
    //   if (abs(ref_vel) <= 2.0)
    //     ref_vel = 0;
    //   cout << ref_vel << endl;
    }

    void RL_Balance::wheel_state_callback(const sensor_msgs::msg::JointState & msg)
    {
      if (first_wheel_msg == true)
      {
        first_wheel_angle[0] = msg.position[0];
        first_wheel_angle[1] = msg.position[1];
        first_wheel_msg = false;
      }
      wheel_angle[0] = float_t(msg.position[0] - first_wheel_angle[0]);
      wheel_angle[1] = float_t(msg.position[1] - first_wheel_angle[1]);
      wheel_speed[0] = msg.velocity[0];
      wheel_speed[1] = msg.velocity[1];
    }

    void RL_Balance::mode_srv_callback(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                            std::shared_ptr<std_srvs::srv::SetBool::Response> response)
    {
        if (request->data == true)
        {
            mode = true;
            stand_up = true;
            RCLCPP_INFO(this->get_logger(), "Incoming request to start balance control");
        }
        else
        {
            mode = false;
            RCLCPP_INFO(this->get_logger(), "Incoming request to stop balance control");
        }
        response->success = true;
    }

    void RL_Balance::check_params()
    {
        pitch_offset = this->get_parameter("pitch_offset").get_parameter_value().get<std::float_t>();
        Kt = this->get_parameter("Kt").get_parameter_value().get<std::float_t>();
        Kb = this->get_parameter("Kb").get_parameter_value().get<std::float_t>();
    }

    void RL_Balance::get_states()
    {
      // get phi
      phi_tmp = fmod((2*M_PI + yaw - pre_phi), 2*M_PI);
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
      psi = pitch + pitch_offset;
      d_psi = d_pitch;
      d_phi = d_yaw;

      // get theta_l
      theta_l_tmp = fmod((2*M_PI + wheel_angle[LEFT_WHEEL] - pre_theta_l), 2*M_PI);
      if (theta_l_tmp > M_PI)
          theta_l += (theta_l_tmp - 2*M_PI);
      else if (theta_l_tmp < -M_PI)
          theta_l += (theta_l_tmp + 2*M_PI);
      else
          theta_l += theta_l_tmp;
      pre_theta_l = theta_l;

      // get theta_r
      theta_r_tmp = fmod((2*M_PI + wheel_angle[RIGHT_WHEEL] - pre_theta_r), 2*M_PI);
      if (theta_r_tmp > M_PI)
          theta_r += (theta_r_tmp - 2*M_PI);
      else if (theta_r_tmp < -M_PI)
          theta_r += (theta_r_tmp + 2*M_PI);
      else
          theta_r += theta_r_tmp;
      pre_theta_r = theta_r;

      // get theta, d_theta and i_theta
      theta = -0.5 * (theta_l + theta_r) + psi;
      i_theta += theta * Ts;
      d_theta = 0.5 * (wheel_speed[LEFT_WHEEL] + wheel_speed[RIGHT_WHEEL]) + d_psi;

      // form state vector
      x_real[0] = i_theta;
      x_real[1] = theta;
      x_real[2] = psi;
      x_real[3] = d_theta;
      x_real[4] = d_psi;
      x_real[5] = phi;
      x_real[6] = d_phi;
    }

    torch::Tensor RL_Balance::to_torch(std::deque<torch::Tensor>& history) {
        // Convert history buffer to stacked tensor
        std::vector<torch::Tensor> stacked(history.begin(), history.end());
        torch::Tensor states = torch::stack(stacked, 1);
        // return states.view({1, -1});
        return states.reshape({1, -1});
    }

    void RL_Balance::timer_callback()
    {

        auto start = high_resolution_clock::now();
        auto duration = duration_cast<microseconds>(start - prev_time).count();
        real_ts = float_t(duration) / 1000000.0;
        // cout << real_ts << endl;

        auto state_msg = std_msgs::msg::Float64MultiArray();
        state_msg.data.resize(7);
        get_states();
        //   state_msg.data = x_real;
        state_msg.data = std::vector<double>{theta_l, wheel_speed[0],
                                            theta_r, wheel_speed[1],
                                            -psi, phi,
                                            0.0};//x_real;//std::vector<double>{ref_x(0), ref_x(1), ref_x(2), ref_x(3), ref_x(4), ref_x(5), ref_x(6)};//

        // auto kf_state_msg = std_msgs::msg::Float64MultiArray();
        // z_kf.setZero();
        // z_kf << theta, psi, d_theta, d_psi, phi, d_phi;

        // if (state_estimation == "lkf")
        //     x_kf = lkf.step(u_kf, z_kf);
        // else if (state_estimation == "ekf")
        //     x_kf = ekf.step(dyn, u_kf, z_kf);
        // else if (state_estimation == "ukf")
        //     x_kf = ukf.step(dyn, u_kf, z_kf);

        // if (state_estimation == "none")
        // {
        //     // cur_x = x_real;
        //     cur_x = Eigen::Map<Eigen::VectorXd, Eigen::Unaligned>(x_real.data(), x_real.size());
        // }
        // else
        // {
        //     x_kf[0] = lpf_i_theta.update(x_kf[0]);
        //     x_kf[1] = lpf_theta.update(x_kf[1]);
        //     x_kf[2] = lpf_psi.update(x_kf[2]);
        //     x_kf[3] = lpf_d_theta.update(x_kf[3]);
        //     x_kf[4] = lpf_d_psi.update(x_kf[4]);
        //     x_kf[5] = lpf_phi.update(x_kf[5]);
        //     x_kf[6] = lpf_d_phi.update(x_kf[6]);
        //     cur_x = x_kf;
        // }

        // for (int i=0; i<7; i++)
        //     kf_state_msg.data.push_back(x_kf(i));

        if (mode == true and std::abs(pitch) < 0.6)
        {

            // ref_x(PSI) = 0.0;
            // ref_x(D_PSI) = 0.0;
            // ref_x(D_THETA) = ref_vel;
            // ref_x(D_PHI) = ref_d_phi;
            // // ref_x(PHI) = cur_x(PHI);
            // ref_x(PHI) += (ref_d_phi * real_ts);

            // if (abs(u[0]) < torq_max)
            // {
            //     ref_x(THETA) += (ref_vel * real_ts);
            //     ref_x(I_THETA) += (ref_x(THETA) * real_ts);
            // }

            // compute observation
            obs_vec[0] = theta_l * dof_pos;
            obs_vec[1] = wheel_speed[0] * dof_vel;
            obs_vec[2] = theta_r * dof_pos;
            obs_vec[3] = wheel_speed[1] * dof_vel;
            obs_vec[4] = psi * base_ang;
            obs_vec[5] = phi * base_ang;
            obs_vec[6] = 0.0;
            obs_vec[7] = pre_u[0] / ACTION_SCALE;//0.0;//
            obs_vec[8] = pre_u[1] / ACTION_SCALE;//0.0;//
            single_obs = torch::from_blob(obs_vec.data(), {1, 9}, torch::kFloat32);
            obs_buf_history.push_back(single_obs);
            obs_buf_history.pop_front();
            obs_buf = to_torch(obs_buf_history);

            // apply obs and get action
            action_ = policy.forward({obs_buf}).toTensor();
            torque_ = action_ * ACTION_SCALE;
            // cout << torque_ << endl;

            // u.assign(action_.data_ptr<float>(), action_.data_ptr<float>() + action_.numel());
            u.assign(torque_.data_ptr<float>(), torque_.data_ptr<float>() + torque_.numel());
            // u[0] *= ACTION_SCALE;
            // u[1] *= ACTION_SCALE;
            // cout << u[0] << " " << u[1] << endl;
            pre_u = u;
            u = vbmath::clip(u, float_t(-torq_max), float_t(torq_max));
            // cout << u[0] << " " << u[1] << endl;
            // cout << "---" << endl;
            // for (int i = 0; i < 9; i++)
            // {
            //     cout << obs_vec[i] << " ";
            // }
            // cout << endl << "---" << endl;
            // cout << single_obs << endl;
            // u = {0.0, 0.0};
        }
        else
        {
            u = {0.0, 0.0};
            ref_x(THETA) = cur_x(THETA);
            ref_x(I_THETA) = cur_x(I_THETA);
        }

        left_torq_msg.data = vbmath::fric_comp((float)(u[0]), (float)(gain), (float)(offset)) * Kt;
        right_torq_msg.data = vbmath::fric_comp((float)(u[1]), (float)(gain), (float)(offset)) * Kt;

        // u_kf.setZero();
        // u_kf << -left_torq_msg.data, -right_torq_msg.data;

        wheel_left_cmd_pub->publish(left_torq_msg);
        wheel_right_cmd_pub->publish(right_torq_msg);
        state_pub->publish(state_msg);
        // kf_state_pub->publish(kf_state_msg);

        // check_params();
        // cout << pitch_offset << endl;

        // auto stop = high_resolution_clock::now();
        // auto duration = duration_cast<microseconds>(stop - start).count();
        // auto duration = duration_cast<microseconds>(start - prev_time).count();

        if (duration > 100000)
            RCLCPP_INFO(this->get_logger(), "  dt: %ld us", duration);

        prev_time = start;
        pre_ref_vel = ref_vel;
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

    // auto lqr = std::make_shared<lqr_balance_cpp::lqr_Balance>(options);
    // exec.add_node(lqr);

    // exec.spin();

    // // Завершаем CyphalBridge:BridgeNode
    // for (auto wrapper : node_wrappers) {
    //     exec.remove_node(wrapper.get_node_base_interface());
    // }
    // node_wrappers.clear();

    rclcpp::spin(std::make_shared<rl_balance_cpp::RL_Balance>(options));
    rclcpp::shutdown();
    return 0;
}


#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rl_balance_cpp::RL_Balance)
