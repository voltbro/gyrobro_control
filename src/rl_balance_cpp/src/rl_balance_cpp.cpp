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
#define NUM_SINGLE_OBS  10       // One stack of observations
// #define NUM_SINGLE_OBS  12       // One stack of observations
#define NUM_FRAME_STACKS 10     // History length
#define NUM_ACTIONS 2           // Number of actions
// #define DECIMATION 4            // Physics steps per control step
#define ACTION_SCALE 2.0 //3.0 //         // Scale for policy output
// #define MAX_ITR 1e5             // Maximum iterations

#define FILENAME "./datasets/gyrobro_rl_data_"

// Observation scaling factors
double dof_pos = 0.5; //1.0 / 6.0;
double dof_vel = 0.05f;
double base_ang = 2.5f;

#define LEFT_WHEEL 0
#define RIGHT_WHEEL 1


namespace rl_balance_cpp
{
    RL_Balance::RL_Balance(const rclcpp::NodeOptions & options)
    : Node("rl_balance_cpp", options), count_(0)
    {
        dim_x = 7;
        dim_u = 2;
        dim_z = 6;

        // Объявляем параметр filename с дефолтным значением пустой строки
        this->declare_parameter<std::string>("filename", "");
        // Получаем значение параметра filename
        this->get_parameter("filename", filename);

        this->declare_parameter("freq", 500.0);
        this->declare_parameter("wheels_left_cmd_topic", "wheels/left/torque");
        this->declare_parameter("wheels_right_cmd_topic", "wheels/right/torque");
        this->declare_parameter("wheels_state_topic", "wheels/state");
        this->declare_parameter("imu_topic", "bhi360/imu");
        this->declare_parameter("cmd_vel_topic", "cmd_vel_gyrobro");
        this->declare_parameter("state_estimation", "none");
        this->declare_parameter("pitch_offset", 0.035);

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
        this->declare_parameter("max_torq_rl", 3.0);

        this->declare_parameter("lpf_theta_cutoff", 500.0);
        this->declare_parameter("lpf_i_theta_cutoff", 500.0);
        this->declare_parameter("lpf_d_theta_cutoff", 500.0);
        this->declare_parameter("lpf_psi_cutoff", 500.0);
        this->declare_parameter("lpf_d_psi_cutoff", 500.0);
        this->declare_parameter("lpf_phi_cutoff", 500.0);
        this->declare_parameter("lpf_d_phi_cutoff", 500.0);

        this->declare_parameter("Rw", 0.0795);

        Rw = this->get_parameter("Rw").get_parameter_value().get<std::float_t>();

        std::string wheels_left_cmd_topic = this->get_parameter("wheels_left_cmd_topic").get_parameter_value().get<std::string>();
        std::string wheels_right_cmd_topic = this->get_parameter("wheels_right_cmd_topic").get_parameter_value().get<std::string>();
        std::string wheels_state_topic = this->get_parameter("wheels_state_topic").get_parameter_value().get<std::string>();
        std::string imu_topic = this->get_parameter("imu_topic").get_parameter_value().get<std::string>();
        std::string cmd_vel_topic = this->get_parameter("cmd_vel_topic").get_parameter_value().get<std::string>();
        std::float_t freq = this->get_parameter("freq").get_parameter_value().get<std::float_t>();
        state_estimation = this->get_parameter("state_estimation").get_parameter_value().get<std::string>();

        gain = this->get_parameter("gain").get_parameter_value().get<std::float_t>();
        offset = this->get_parameter("offset").get_parameter_value().get<std::float_t>();

        torq_max = this->get_parameter("max_torq_rl").get_parameter_value().get<std::float_t>();
        // cout << "!!!!!!!!!!!!!!" << torq_max << endl;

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
        ref_vel = 0.0;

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

        // RL Controller Initialization
        u.resize(dim_u);
        pre_u.resize(dim_u);
        // ref_x.resize(dim_x);
        // cur_x.resize(dim_x);
        // cur_x.setZero();
        obs_vec.resize(NUM_SINGLE_OBS);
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

        cout << "Friction compensator parameters:" << endl;
        cout << "  Gain: " << gain << endl;
        cout << "  Offset: " << offset << endl;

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
            "quaternion/x" << "," <<
            "quaternion/y" << "," <<
            "quaternion/z" << "," <<
            "quaternion/w" << "," <<
            "ang_vel/x" << "," <<
            "ang_vel/y" << "," <<
            "ang_vel/z" << "," <<
            "acc/x" << "," <<
            "acc/y" << "," <<
            "acc/z" << "," <<
            "/wheels/left/voltage" << "," <<
            "/wheels/right/voltage" <<
            "\n";
        file.close();
        time_init = high_resolution_clock::now();
        quaternion.resize(4);
        ang_vel.resize(3);
        accel.resize(3);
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

      quaternion(0) = msg.orientation.x;
      quaternion(1) = msg.orientation.y;
      quaternion(2) = msg.orientation.z;
      quaternion(3) = msg.orientation.w;

      ang_vel(0) = msg.angular_velocity.x;
      ang_vel(1) = msg.angular_velocity.y;
      ang_vel(2) = msg.angular_velocity.z;

      accel(0) = msg.linear_acceleration.x;
      accel(1) = msg.linear_acceleration.y;
      accel(2) = msg.linear_acceleration.z;
    }

    void RL_Balance::cmd_vel_callback(const geometry_msgs::msg::Twist & msg)
    {
    //   ref_vel = lpf_ref_vel.update(msg.linear.x)*1.0;
        // if (abs(msg.linear.x) < 3.0)
        //     ref_vel = msg.linear.x * 0.8;
        // else if (abs(msg.linear.x) > 3.0 && abs(msg.linear.x) < 8.0)
        //     ref_vel = msg.linear.x * 0.72;
        // else if (abs(msg.linear.x) > 8.0)
        //     ref_vel = msg.linear.x * 0.67;
        ref_vel = 0.0;//msg.linear.x / Rw;
        ref_d_phi = 0.0;//msg.angular.z;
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

    float RL_Balance::angle_wrap(float q)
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


    }

    torch::Tensor RL_Balance::to_torch(std::deque<torch::Tensor>& history) {
        // Convert history buffer to stacked tensor
        std::vector<torch::Tensor> stacked(history.begin(), history.end());
        torch::Tensor states = torch::stack(stacked, 1);
        // return states.view({1, -1});
        return states.reshape({1, -1});
    }

    void RL_Balance::appendVectorToCSV(std::chrono::time_point<std::chrono::high_resolution_clock> cur_time,
                            const std::vector<double>& vec,
                            const float &left_voltage,
                            const float &right_voltage,
                            VectorXd &quaternion,
                            VectorXd &ang_vel,
                            VectorXd &accel,
                            const std::string& filename)
    {
        std::ofstream file(filename, std::ios::app); // Открытие файла для добавления
        if (file.is_open()) {
            file << float_t(duration_cast<microseconds>(cur_time - time_init).count()) << ",";
            for (size_t i = 0; i < vec.size(); ++i)
                file << vec[i] << ",";
            for (int i = 0; i < 4; i++)
                file << quaternion(i) << ",";
            for (int i = 0; i < 3; i++)
                file << ang_vel(i) << ",";
            for (int i = 0; i < 3; i++)
                file << accel(i) << ",";
            file << left_voltage << ",";
            file << right_voltage;
            file << "\n";
            file.close();
        } else {
            std::cerr << "Ошибка открытия файла для записи!" << std::endl;
        }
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

        // get delta_x
        wheel_vel_integral += (0.5 * (wheel_speed[LEFT] - wheel_speed[RIGHT]) * real_ts * Rw);
        ref_wheel_vel_integral += (ref_vel * real_ts);
        delta_x = ref_wheel_vel_integral - wheel_vel_integral;

        state_msg.data = std::vector<double>{angle_wrap(theta_l), wheel_speed[0],
                                            angle_wrap(theta_r), wheel_speed[1],
                                            psi, phi,
                                            ref_vel};//x_real;//std::vector<double>{ref_x(0), ref_x(1), ref_x(2), ref_x(3), ref_x(4), ref_x(5), ref_x(6)};//

        if (mode == true and std::abs(pitch) < 0.6)
        {

            // compute observations for usual policies
            // obs_vec[0] = (cos(angle_wrap(theta_l)) + 1.0) * dof_pos;
            // obs_vec[1] = (sin(angle_wrap(theta_l)) + 1.0) * dof_pos;
            // obs_vec[2] = wheel_speed[0] * dof_vel;
            // obs_vec[3] = (cos(angle_wrap(theta_r)) + 1.0) * dof_pos;
            // obs_vec[4] = (sin(angle_wrap(theta_r)) + 1.0) * dof_pos;
            // obs_vec[5] = wheel_speed[1] * dof_vel;
            // obs_vec[6] = psi * base_ang;
            // obs_vec[7] = phi * base_ang;
            // obs_vec[8] = ref_vel;
            // obs_vec[9] = pre_u[0] / ACTION_SCALE;//0.0;//
            // obs_vec[10] = pre_u[1] / ACTION_SCALE;//0.0;//
            // obs_vec[11] = delta_x;
            // single_obs = torch::from_blob(obs_vec.data(), {1, NUM_SINGLE_OBS}, torch::kFloat32);
            // obs_buf_history.push_back(single_obs);
            // obs_buf_history.pop_front();
            // obs_buf = to_torch(obs_buf_history);

            // compute observations for usual policies
            obs_vec[0] = theta_l;
            obs_vec[1] = wheel_speed[LEFT];
            obs_vec[2] = theta_r;
            obs_vec[3] = wheel_speed[RIGHT];
            obs_vec[4] = psi;
            obs_vec[5] = phi;
            obs_vec[6] = ref_vel;
            obs_vec[7] = pre_u[LEFT] / ACTION_SCALE;//0.0;//
            obs_vec[8] = pre_u[RIGHT] / ACTION_SCALE;//0.0;//
            obs_vec[9] = delta_x;
            single_obs = torch::from_blob(obs_vec.data(), {1, NUM_SINGLE_OBS}, torch::kFloat32);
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
            // ref_x(THETA) = cur_x(THETA);
            // ref_x(I_THETA) = cur_x(I_THETA);
        }

        left_torq_msg.data = vbmath::fric_comp((float)(u[0]), (float)(gain), (float)(offset));
        right_torq_msg.data = vbmath::fric_comp((float)(u[1]), (float)(gain), (float)(offset));

        // u_kf.setZero();
        // u_kf << -left_torq_msg.data, -right_torq_msg.data;

        wheel_left_cmd_pub->publish(left_torq_msg);
        wheel_right_cmd_pub->publish(right_torq_msg);
        state_pub->publish(state_msg);

        appendVectorToCSV(start, state_msg.data, left_torq_msg.data, right_torq_msg.data, quaternion, ang_vel, accel, filename);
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
