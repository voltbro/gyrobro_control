#ifndef RL_BALANCE_CPP_HPP_
#define RL_BALANCE_CPP_HPP_

#if __INTELLISENSE__
#undef __ARM_NEON
#undef __ARM_NEON__
#endif

#define I_THETA 0
#define THETA   1
#define PSI     2
#define D_THETA 3
#define D_PSI   4
#define PHI     5
#define D_PHI   6

#define LEFT 0
#define RIGHT 1

#include <torch/torch.h>
#include <torch/script.h>

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <math.h>
#include <iostream>
#include <deque>
#include <filesystem>

#include "rclcpp/rclcpp.hpp"
#include "class_loader/class_loader.hpp"
#include "rclcpp_components/node_factory.hpp"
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

#include "LowPassFilter.hpp"
#include "LinearKalmanFilter.hpp"
#include "ExtendedKalmanFilter.hpp"
#include "UnscentedKalmanFilter.hpp"
#include "GyrobroDynamics.hpp"
#include "ss.hpp"
#include "vbmath.hpp"

using namespace std::chrono_literals;
using namespace std::chrono;
// using namespace std;
using namespace Eigen;
using std::placeholders::_1;
using std::placeholders::_2;


namespace rl_balance_cpp
{

    class RL_Balance : public rclcpp::Node
    {
        public:
            RL_Balance(const rclcpp::NodeOptions & options);

        private:
            void imu_callback(const sensor_msgs::msg::Imu & msg);
            void cmd_vel_callback(const geometry_msgs::msg::Twist & msg);
            void wheel_state_callback(const sensor_msgs::msg::JointState & msg);
            void mode_srv_callback(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                            std::shared_ptr<std_srvs::srv::SetBool::Response> response);
            // float clip(float n, float lower, float upper);
            // float compensate_friction(float gain, float offset);
            void check_params();
            void get_states();
            void timer_callback();
            float angle_wrap(float q);
            torch::Tensor to_torch(std::deque<torch::Tensor>& history);

            void appendVectorToCSV(std::chrono::time_point<std::chrono::high_resolution_clock> cur_time,
                            const std::vector<double>& vec,
                            const float &left_voltage,
                            const float &right_voltage,
                            VectorXd &quaternion,
                            VectorXd &ang_vel,
                            VectorXd &accel,
                            const std::string& filename);

            bool first_control_step;

            std::chrono::time_point<std::chrono::high_resolution_clock> prev_time;

            rclcpp::TimerBase::SharedPtr timer_;
            rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr wheel_left_cmd_pub;
            rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr wheel_right_cmd_pub;
            rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr state_pub;
            rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr kf_state_pub;
            rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
            rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;
            rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr wheel_state_sub;
            rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr mode_srv;
            size_t count_;

            std_msgs::msg::Float64 left_torq_msg;
            std_msgs::msg::Float64 right_torq_msg;

            std::float_t Ts;
            std::float_t real_ts;

            std::string state_estimation;

            std::float_t torq_max;
            std::float_t Kt;
            std::float_t Kb;
            // std::float_t Kp;
            // std::float_t Ki;
            // std::float_t Kd;
            // std::float_t Kp_vel;
            // std::float_t Ki_vel;
            // std::float_t Kd_vel;
            // std::float_t Kp_phi;
            // std::float_t Ki_phi;
            // MatrixXd K_lqr;
            // MatrixXd K_fb;
            vector<float> u;
            vector<float> pre_u;
            VectorXd e;
            VectorXd ref_x, cur_x;

            std::float_t pitch_offset;

            std::vector<double> x_real;

            // VectorXd x_real;

            // std::float_t x_lkf[7];

            std::float_t pitch;
            std::float_t d_pitch;
            std::float_t ref_pitch;
            std::float_t ref_vel;
            std::float_t pre_ref_vel;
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

            std::float_t Rw;
            // std::float_t d_e;
            // std::float_t i_e;
            // std::float_t pre_e;
            // std::float_t u;
            // std::float_t e_rvel;
            // std::float_t d_e_rvel;
            // std::float_t i_e_rvel;
            // std::float_t pre_e_rvel;
            std::float_t ref_psi;
            std::float_t ref_phi;
            std::float_t ref_theta;

            // std::float_t ref_d_theta_l;
            // std::float_t e_dtheta_l;
            // std::float_t d_e_dtheta_l;
            // std::float_t i_e_dtheta_l;
            // std::float_t pre_e_dtheta_l;
            // std::float_t u_l;
            // std::float_t Kp_dtheta_l;
            // std::float_t Ki_dtheta_l;
            // std::float_t Kd_dtheta_l;

            // std::float_t u_d_phi;

            bool mode;
            bool stand_up;

            LowPassFilter lpf_i_theta;
            LowPassFilter lpf_d_theta;
            LowPassFilter lpf_theta;
            LowPassFilter lpf_psi;
            LowPassFilter lpf_d_psi;
            LowPassFilter lpf_phi;
            LowPassFilter lpf_d_phi;

            float_t lpf_theta_cutoff;
            float_t lpf_i_theta_cutoff;
            float_t lpf_d_theta_cutoff;
            float_t lpf_psi_cutoff;
            float_t lpf_d_psi_cutoff;
            float_t lpf_phi_cutoff;
            float_t lpf_d_phi_cutoff;

            LowPassFilter lpf_ref_vel;

            int dim_x;
            int dim_u;
            int dim_z;
            LinearKalmanFilter lkf;
            ExtendedKalmanFilter ekf;
            UnscentedKalmanFilter ukf;
            VectorXd z_kf;
            VectorXd u_kf;
            VectorXd x_kf;

            std::float_t gain;
            std::float_t offset;

            GyrobroDynamics dyn;

            torch::jit::script::Module policy;
            std::deque<torch::Tensor> obs_buf_history;
            torch::Tensor single_obs;
            std::vector<float> obs_vec;
            torch::Tensor obs_buf;
            torch::Tensor action_;
            torch::Tensor torque_;

            std::chrono::time_point<std::chrono::high_resolution_clock> time_init;
            std::string filename;

            VectorXd quaternion, ang_vel, accel;

            double delta_x, wheel_vel_integral, ref_wheel_vel_integral;

    };
}

#endif  // RL_BALANCE_CPP_HPP_
