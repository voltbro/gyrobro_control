#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <math.h>
#include <iostream>

#include "mpc_balance_cpp/mpc_balance_cpp.hpp"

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

#include "OsqpEigen/OsqpEigen.h"

#define LEFT_WHEEL 0
#define RIGHT_WHEEL 1

#define STATE_VECTOR_SIZE 9
#define FILENAME "gyrobro_mpc_data"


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


namespace mpc_balance_cpp
{
    MPC_Balance::MPC_Balance(const rclcpp::NodeOptions & options)
    : Node("mpc_balance_cpp", options), count_(0)
    {
        // Объявляем параметр filename с дефолтным значением пустой строки
        this->declare_parameter<std::string>("filename", "");
        // Получаем значение параметра filename

        this->get_parameter("filename", filename);

        // OsqpEigen::Solver solver;
        this->declare_parameter("freq", 500.0);
        this->declare_parameter("wheels_left_cmd_topic", "wheels/left/torque");
        this->declare_parameter("wheels_right_cmd_topic", "wheels/right/torque");
        this->declare_parameter("wheels_state_topic", "wheels/state");
        this->declare_parameter("imu_topic", "bhi360/imu");
        this->declare_parameter("cmd_vel_topic", "cmd_vel_gyrobro");
        this->declare_parameter("state_estimation", "none");
        this->declare_parameter("pitch_offset", 0.035);
        this->declare_parameter("x0_ekf", std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}); //rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("P0_ekf", std::vector<double>{0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1});
        this->declare_parameter("sigma_ekf", std::vector<double>{2.0, 2.0, 1.0, 0.05, 0.1, 0.02});
        this->declare_parameter("Q_ekf", std::vector<double>{0.000000003, 0.001, 1.0, 1000.0, 100.0, 0.0001, 1.0});
        this->declare_parameter("gain", 0.0);
        this->declare_parameter("offset", 0.0);
        // physical parameters
        this->declare_parameter("g", 9.81);
        this->declare_parameter("m", 0.977);
        this->declare_parameter("hw", 0.045);
        this->declare_parameter("Rw", 0.0795);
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

        this->declare_parameter("n_horizon_mpc", 150);
        this->declare_parameter("max_torq_mpc", 5.0);
        this->declare_parameter("max_psi_mpc", 0.3);
        this->declare_parameter("Q_mpc", std::vector<double>{0.0, 40.0, 5000.0, 16.0, 100.0, 500.0, 50.0});
        this->declare_parameter("R_mpc", 20000.0);

        std::string wheels_left_cmd_topic = this->get_parameter("wheels_left_cmd_topic").get_parameter_value().get<std::string>();
        std::string wheels_right_cmd_topic = this->get_parameter("wheels_right_cmd_topic").get_parameter_value().get<std::string>();
        std::string wheels_state_topic = this->get_parameter("wheels_state_topic").get_parameter_value().get<std::string>();
        std::string imu_topic = this->get_parameter("imu_topic").get_parameter_value().get<std::string>();
        std::string cmd_vel_topic = this->get_parameter("cmd_vel_topic").get_parameter_value().get<std::string>();
        std::float_t freq = this->get_parameter("freq").get_parameter_value().get<std::float_t>();
        state_estimation = this->get_parameter("state_estimation").get_parameter_value().get<std::string>();

        std::vector<double> x0_ekf_ = this->get_parameter("x0_ekf").as_double_array();//{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};//
        std::vector<double> P0_ekf_ = this->get_parameter("P0_ekf").as_double_array();//{0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1};//
        std::vector<double> sigma_ekf_ = this->get_parameter("sigma_ekf").as_double_array();//{1.0, 0.1, 0.1, 0.05, 0.1, 0.02};//
        std::vector<double> Q_ekf_ = this->get_parameter("Q_ekf").as_double_array();//{0.3, 0.1, 50.0, 1000.0, 500.0, 0.1, 1.0};//

        gain = this->get_parameter("gain").get_parameter_value().get<std::float_t>();
        offset = this->get_parameter("offset").get_parameter_value().get<std::float_t>();

        std::float_t g = this->get_parameter("g").get_parameter_value().get<std::float_t>();
        std::float_t m = this->get_parameter("m").get_parameter_value().get<std::float_t>();
        std::float_t hw = this->get_parameter("hw").get_parameter_value().get<std::float_t>();
        Rw = this->get_parameter("Rw").get_parameter_value().get<std::float_t>();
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

        std::vector<double> Q_mpc_ = this->get_parameter("Q_mpc").as_double_array();
        std::float_t R_mpc_ = this->get_parameter("R_mpc").get_parameter_value().get<std::float_t>();
        std::int16_t n_horizon_mpc = this->get_parameter("n_horizon_mpc").get_parameter_value().get<std::int16_t>();
        std::float_t max_torq_mpc = this->get_parameter("max_torq_mpc").get_parameter_value().get<std::float_t>();
        std::float_t max_psi_mpc = this->get_parameter("max_psi_mpc").get_parameter_value().get<std::float_t>();

        check_params();

        Ts = 1e0/freq;
        auto timer_period = Ts * 1000ms;

        mode_srv = this->create_service<std_srvs::srv::SetBool>("gyrobro_mode", std::bind(&MPC_Balance::mode_srv_callback, this, _1, _2));

        wheel_left_cmd_pub = this->create_publisher<std_msgs::msg::Float64>(wheels_left_cmd_topic, 1);
        wheel_right_cmd_pub = this->create_publisher<std_msgs::msg::Float64>(wheels_right_cmd_topic, 1);
        state_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("ref_state", 10);
        kf_state_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("filtered_state", 10);

        imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(imu_topic, 10, std::bind(&MPC_Balance::imu_callback, this, _1));
        cmd_vel_sub = this->create_subscription<geometry_msgs::msg::Twist>(cmd_vel_topic, 10, std::bind(&MPC_Balance::cmd_vel_callback, this, _1));
        wheel_state_sub = this->create_subscription<sensor_msgs::msg::JointState>(wheels_state_topic, 10, std::bind(&MPC_Balance::wheel_state_callback, this, _1));

        timer_ = this->create_wall_timer(timer_period, std::bind(&MPC_Balance::timer_callback, this));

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
        first_wheel_angle[RIGHT_WHEEL] = 0;
        first_wheel_angle[LEFT_WHEEL] = 0;
        wheel_angle[RIGHT_WHEEL] = 0;
        wheel_angle[LEFT_WHEEL] = 0;
        wheel_speed[RIGHT_WHEEL] = 0;
        wheel_speed[LEFT_WHEEL] = 0;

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
        // lpf_ref_vel.reconfigureFilter(Ts, 5.0);

        x_real.resize(7);

        mode = false;
        stand_up = false;

        // Kalman Filters Initialization
        dim_x = 7;
        dim_u = 2;
        dim_z = 6;

        Eigen::Map<Eigen::VectorXd> v1_ekf(sigma_ekf_.data(), sigma_ekf_.size());
        Eigen::Map<Eigen::VectorXd> v2_ekf(Q_ekf_.data(), Q_ekf_.size());
        Eigen::Map<Eigen::VectorXd> v3_ekf(P0_ekf_.data(), P0_ekf_.size());

        MatrixXd AA;
        MatrixXd BB;
        MatrixXd CC;
        MatrixXd H_ekf(dim_z, dim_x);
        MatrixXd Q_ekf(dim_x, dim_x);
        MatrixXd R_ekf(dim_z, dim_z);
        MatrixXd P0_ekf(dim_x, dim_x);
        x_kf.resize(dim_x);
        u_kf.resize(dim_u);
        z_kf.resize(dim_z);
        u_kf.setZero();

        // Nonlinear dynamics for EKF
        dyn.set_timestep(Ts);
        dyn.set_physical_params(g, m, hw, Rw, M, W, D, h, fm, fw, M_stator, R_stator, hw_stator, Rm, Jm, Kt, Kb, n);
        dyn.ss_model(AA, BB, CC);
        // auto [Ad, Bd] = ss::c2d(AA, BB, Ts);

        // Extended Kalman Filter
        R_ekf = v1_ekf.array().matrix().asDiagonal();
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
        P0_ekf = v3_ekf.array().matrix().asDiagonal();
        x_kf.setZero();
        H_ekf = CC;

        ekf.set_params(H_ekf, Q_ekf, R_ekf);
        ekf.set_initial_estimate(x_kf, P0_ekf);

        // MPC Controller Initialization
        u.resize(dim_u);
        ref_x.resize(dim_x);
        cur_x.resize(dim_x);
        cur_x.setZero();
        // VectorXd R_mpc(dim_u);
        // VectorXd Q_mpc(dim_x);
        // VectorXd R_(dim_u);
        // VectorXd Q_(dim_x);
        Q_mpc.resize(dim_x);
        Q_mpc_standup.resize(dim_x);
        Q_.resize(dim_x);
        R_mpc.resize(dim_u);
        R_mpc_standup.resize(dim_u);
        R_.resize(dim_u);

        R_mpc << R_mpc_, R_mpc_;
        Eigen::Map<Eigen::VectorXd> v1_mpc(Q_mpc_.data(), Q_mpc_.size());
        Q_mpc = v1_mpc;

        // R_mpc_standup << 1.0, 1.0;
        // Q_mpc_standup << 0.0, 3.0, 100.0, 0.0, 2.0, 28.0, 1.0;

        // Variables for standing up
        K_fb.resize(2, dim_x);
        K_fb << -0.000783006, -0.0248436, -15.6039, -0.372095, -2.52597, 0.0, 0.0,
                -0.000783006, -0.0248436, -15.6039, -0.372095, -2.52597, 0.0, 0.0;


        Matrix<double, 7, 1> xMax, xMin;
        Eigen::Matrix<double, 2, 1> uMax, uMin;
        xMax << OsqpEigen::INFTY, OsqpEigen::INFTY, max_psi_mpc, 10000, 10000, OsqpEigen::INFTY, 10000;
        xMin << -OsqpEigen::INFTY, -OsqpEigen::INFTY, -max_psi_mpc, -10000, -10000, -OsqpEigen::INFTY, -10000;
        uMax << max_torq_mpc, max_torq_mpc;
        uMin << -max_torq_mpc, -max_torq_mpc;

        prob.set_timestep(Ts);
        prob.set_horizon(n_horizon_mpc);
        prob.set_model_params(g, m, hw, Rw, M, W, D, h, fm, fw, M_stator, R_stator, hw_stator, Rm, Jm, Kt, Kb, n);
        prob.set_constraints(xMax, xMin, uMax, uMin);
        prob.set_weights(Q_mpc, R_mpc);
        prob.initMPC();

        //----------------------------------

        RCLCPP_INFO(this->get_logger(), "MPC Balance C++ version started with frequency %6.1lf Hz", freq);
        cout << "MPC Controller Parameters:" << endl;
        cout << "  Q: [" << v1_mpc.transpose() << "]" << endl;
        cout << "  R: [" << R_mpc(0) << "]" << endl;
        // IOFormat fmt(4, 0, " ", "\n", "", "");
        // cout << "  K: [" << K_mpc.row(0).format(fmt) << "]" << endl;

        cout << "Extended Kalman Filter Params:" << endl;
        cout << "  Q: [" << v2_ekf.transpose() << "]" << endl;
        cout << "  R: [" << v1_ekf.transpose() << "]" << endl;

        cout << "Friction compensator parameters:" << endl;
        cout << "  Gain: " << gain << endl;
        cout << "  Offset: " << offset << endl;

        counter = 0;

        filename = FILENAME + filename + ".csv";
        cout << filename;
        // Инициализация файла: добавим заголовки
        std::ofstream file(filename);
        file << "time" << "," <<
            "theta_l" << "," <<
            "d_theta_l" << "," <<
            "theta_r" << "," <<
            "d_theta_r" << "," <<
            "psi" << "," <<
            "phi" << "," <<
            "ref_vel" << "," <<
            "/wheels/left/voltage" << "," <<
            "/wheels/right/voltage" << "," <<
            "\n";
        file.close();

        time_init = high_resolution_clock::now();
    }

    void MPC_Balance::imu_callback(const sensor_msgs::msg::Imu & msg)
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

    void MPC_Balance::cmd_vel_callback(const geometry_msgs::msg::Twist & msg)
    {
        // if (abs(msg.linear.x) < 3.0)
        //     ref_vel = msg.linear.x * 0.8;
        // else if (abs(msg.linear.x) > 3.0 && abs(msg.linear.x) < 8.0)
        //     ref_vel = msg.linear.x * 0.72;
        // else if (abs(msg.linear.x) > 8.0)
        //     ref_vel = msg.linear.x * 0.67;
        // cout << msg.linear.x << endl;
      ref_vel = -msg.linear.x;// * 0.8;
      ref_d_phi = -msg.angular.z;
    //   ref_vel *= -1;
    }

    void MPC_Balance::wheel_state_callback(const sensor_msgs::msg::JointState & msg)
    {
      if (first_wheel_msg == true)
      {
        first_wheel_angle[RIGHT_WHEEL] = msg.position[RIGHT_WHEEL];
        first_wheel_angle[LEFT_WHEEL] = msg.position[LEFT_WHEEL];
        first_wheel_msg = false;
      }
      wheel_angle[RIGHT_WHEEL] = -float_t(msg.position[RIGHT_WHEEL] - first_wheel_angle[RIGHT_WHEEL]);
      wheel_angle[LEFT_WHEEL] = (msg.position[LEFT_WHEEL] - first_wheel_angle[LEFT_WHEEL]);
      wheel_speed[RIGHT_WHEEL] = -msg.velocity[RIGHT_WHEEL];
      wheel_speed[LEFT_WHEEL] = msg.velocity[LEFT_WHEEL];
    }

    void MPC_Balance::mode_srv_callback(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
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

    void MPC_Balance::check_params()
    {
        pitch_offset = this->get_parameter("pitch_offset").get_parameter_value().get<std::float_t>();
        Kt = this->get_parameter("Kt").get_parameter_value().get<std::float_t>();
        Kb = this->get_parameter("Kb").get_parameter_value().get<std::float_t>();
    }

    void MPC_Balance::get_states()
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

    float MPC_Balance::angle_wrap(float q)
    {
        // q = std::fmod((q + 2 * M_PI), (4 * M_PI)) - 2 * M_PI;
        // return q;
        // Приводим угол к диапазону [-π, π]
        q = std::fmod(q + 2.0f * M_PI, 4.0f * M_PI); // Сдвигаем в диапазон [0, 2π] и берем по модулю
        if (q < 0) {
            q += 4.0f * M_PI; // Если результат отрицательный, корректируем его
        }
        return q - 2.0f * M_PI; // Сдвигаем обратно в [-π, π]

    }

    void MPC_Balance::appendVectorToCSV(std::chrono::time_point<std::chrono::high_resolution_clock> cur_time,
                            const std::vector<double>& vec,
                            const float &left_voltage,
                            const float &right_voltage,
                            const std::string& filename)
    {
        std::ofstream file(filename, std::ios::app); // Открытие файла для добавления
        file << float_t(duration_cast<microseconds>(cur_time - time_init).count()) << ",";
        if (file.is_open()) {
            for (size_t i = 0; i < vec.size(); ++i) {
                file << vec[i] << ",";
            }
            file << left_voltage << ",";
            file << right_voltage << ",";
            file << "\n";
            file.close();
        } else {
            std::cerr << "Ошибка открытия файла для записи!" << std::endl;
        }
    }

    void MPC_Balance::timer_callback()
    {
      // Start timer for algorithm duration test
      auto start = high_resolution_clock::now();
      // auto duration = duration_cast<microseconds>(start - prev_time).count();
      // real_ts = float_t(duration) / 1000000.0;

      // Get states
      auto state_msg = std_msgs::msg::Float64MultiArray();
      state_msg.data.resize(7);
      get_states();
      state_msg.data = std::vector<double>{ref_x(0), ref_x(1), ref_x(2), ref_x(3), ref_x(4), ref_x(5), ref_x(6)};//x_real;//

      auto kf_state_msg = std_msgs::msg::Float64MultiArray();
      z_kf.setZero();
      z_kf << theta, psi, d_theta, d_psi, phi, d_phi;

      x_kf = ekf.step(dyn, u_kf, z_kf);

      x_kf[0] = lpf_i_theta.update(x_kf[0]);
      x_kf[1] = lpf_theta.update(x_kf[1]); //theta;//
      x_kf[2] = lpf_psi.update(x_kf[2]);
      x_kf[3] = lpf_d_theta.update(x_kf[3]);
      x_kf[4] = lpf_d_psi.update(x_kf[4]);
      x_kf[5] = lpf_phi.update(x_kf[5]);
      x_kf[6] = lpf_d_phi.update(x_kf[6]);

      cur_x = x_kf;

    //   for (int i=0; i<7; i++)
    //       kf_state_msg.data.push_back(x_kf(i));
      kf_state_msg.data = std::vector<double>{angle_wrap(theta_l),
                                            wheel_speed[0],
                                            -angle_wrap(theta_r),
                                            -wheel_speed[1],
                                            (psi),
                                            phi,
                                            (-ref_vel*Rw)};

      if (mode == true and std::abs(pitch) < 0.6)
      {
        ref_x(PSI) =  vbmath::clip(-ref_vel/125, float_t(-0.05), float_t(0.05));
        ref_x(D_PSI) = 0.0;
        ref_x(D_THETA) = ref_vel;
        ref_x(D_PHI) = ref_d_phi;
        ref_x(PHI) += (ref_d_phi * real_ts);
        ref_x(THETA) += (ref_vel * Ts);
        ref_x(I_THETA) += (ref_x(THETA) * real_ts);

        // if (stand_up == true && abs(psi) > 0.05)
        // {
        //     // take u via LQR
        //     u = K_fb * (ref_x - cur_x);
        //     counter += 1;
        //     // cout << counter <<  " " << psi << " " << u(0) << endl;
        // }
        // else
        // {
        //   stand_up = false;

            // solve MPC
            prob.set_x_ref(ref_x);
            prob.solve(cur_x);

            // take u
            u = prob.get_solution();

            // if (std::abs(pitch) > 0.35)
            // {
            //     stand_up = true;
            //     rclcpp::sleep_for(std::chrono::nanoseconds(20000000));
            // }
        // }
        // form reference vector
        // cout << ref_vel << endl;


        // u.setZero();
        u = vbmath::clip(u, float_t(-torq_max), float_t(torq_max));

      }
      else
      {
        u.setZero();
        ref_x(THETA) = cur_x(THETA);
        ref_x(I_THETA) = cur_x(I_THETA);
      }

        // u(0) = 1;
        // u(1) = 1;
        left_torq_msg.data = vbmath::fric_comp((float)((u(LEFT_WHEEL))*1.01), (float)(gain), (float)(offset));
        right_torq_msg.data = vbmath::fric_comp((float)(-u(RIGHT_WHEEL)), (float)(gain), (float)(offset));

        u_kf.setZero();
        u_kf << left_torq_msg.data, right_torq_msg.data;
        // u_kf << u(0), u(1);

        wheel_left_cmd_pub->publish(left_torq_msg);
        wheel_right_cmd_pub->publish(right_torq_msg);
        state_pub->publish(state_msg);
        kf_state_pub->publish(kf_state_msg);

        // appendVectorToCSV(start, kf_state_msg.data, left_torq_msg.data, right_torq_msg.data, FILENAME);

        // check_params();

        auto stop = high_resolution_clock::now();
        auto duration = duration_cast<microseconds>(stop - start).count();
        real_ts = float_t(duration) / 1000000.0;
        // cout << "Duration: " << real_ts << endl;
        // cout << "Action: " << left_torq_msg.data << "  " << right_torq_msg.data << endl;
        // cout << "u: " << u(LEFT_WHEEL) << "  " << u(RIGHT_WHEEL) << endl;
        // cout << "ref_theta: " << ref_x(THETA) << endl;

        // auto duration = duration_cast<microseconds>(start - prev_time).count();

        // if (duration > 100000)
        //     RCLCPP_INFO(this->get_logger(), "  dt: %ld us", duration);

        prev_time = start;
        pre_ref_vel = ref_vel;
    }

}

int main(int argc, char * argv[])
{

    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;

    rclcpp::spin(std::make_shared<mpc_balance_cpp::MPC_Balance>(options));
    rclcpp::shutdown();
    return 0;
}


#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(mpc_balance_cpp::MPC_Balance)
