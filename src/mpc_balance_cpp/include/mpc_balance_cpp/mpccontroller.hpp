// https://github.com/robotology/osqp-eigen

#ifndef _mpccontroller_hpp_
#define _mpccontroller_hpp_

#include <Eigen/Dense>
#include "ss.hpp"
#include "GyrobroDynamics.hpp"
#include "OsqpEigen/OsqpEigen.h"

using namespace Eigen;
using namespace std;

static constexpr int num_states = 7;
static constexpr int num_inputs = 2;
// static constexpr int phor = 120;
// static constexpr int maxPsi = 0.3;
// static constexpr int maxVoltage = 1.0;

class MPCController
{
public:
	MPCController();

    int solve(VectorXd x0);
    VectorXd get_solution();
    void set_x_ref(VectorXd x_ref);
    void set_timestep(double Ts);
    void set_horizon(double horizon);
    void set_model_params(double g,
							double m,
							double hw,
							double Rw,
							double M,
							double W,
							double D,
							double h,
							double fm,
							double fw,
							double M_stator,
							double R_stator,
							double hw_stator,
							double Rm,
							double Jm,
							double Kt,
							double Kb,
							double n);
    void set_constraints(Eigen::Matrix<double, num_states, 1> xMax,
                        Eigen::Matrix<double, num_states, 1> xMin,
                        Eigen::Matrix<double, num_inputs, 1> uMax,
                        Eigen::Matrix<double, num_inputs, 1> uMin);

    void set_weights(Eigen::VectorXd Q,
                    Eigen::VectorXd R);
    void update_weights(Eigen::VectorXd Q,
                    Eigen::VectorXd R);

    void initMPC();

    void castMPCToQPHessian(const Eigen::DiagonalMatrix<double, num_states>& Q,
                        const Eigen::DiagonalMatrix<double, num_inputs>& R,
                        int mpcWindow,
                        Eigen::SparseMatrix<double>& hessianMatrix);

    void castMPCToQPGradient(const Eigen::DiagonalMatrix<double, num_states>& Q,
                         const Eigen::Matrix<double, num_states, 1>& xRef,
                         int mpcWindow,
                         Eigen::VectorXd& gradient);

    void castMPCToQPConstraintMatrix(const Eigen::Matrix<double, num_states, num_states>& dynamicMatrix,
                                 const Eigen::Matrix<double, num_states, num_inputs>& controlMatrix,
                                 int mpcWindow,
                                 Eigen::SparseMatrix<double>& constraintMatrix);

    void castMPCToQPConstraintVectors(const Eigen::Matrix<double, num_states, 1>& xMax,
                                  const Eigen::Matrix<double, num_states, 1>& xMin,
                                  const Eigen::Matrix<double, num_inputs, 1>& uMax,
                                  const Eigen::Matrix<double, num_inputs, 1>& uMin,
                                  const Eigen::Matrix<double, num_states, 1>& x0,
                                  int mpcWindow,
                                  Eigen::VectorXd& lowerBound,
                                  Eigen::VectorXd& upperBound);

    void updateConstraintVectors(const Eigen::Matrix<double, num_states, 1>& x0,
                             Eigen::VectorXd& lowerBound,
                             Eigen::VectorXd& upperBound);

    double getErrorNorm(const Eigen::Matrix<double, num_states, 1>& x,
                        const Eigen::Matrix<double, num_states, 1>& xRef);


private:
    double Ts;
    OsqpEigen::Solver solver;

    // allocate the dynamics matrices
    Eigen::Matrix<double, num_states, num_states> Ad;
    Eigen::Matrix<double, num_states, num_inputs> Bd;

    // allocate the constraints vector
    Eigen::Matrix<double, num_states, 1> xMax;
    Eigen::Matrix<double, num_states, 1> xMin;
    Eigen::Matrix<double, num_inputs, 1> uMax;
    Eigen::Matrix<double, num_inputs, 1> uMin;

    // allocate the weight matrices
    Eigen::DiagonalMatrix<double, num_states> Q;
    Eigen::DiagonalMatrix<double, num_inputs> R;

    // allocate the initial and the reference state space
    Eigen::Matrix<double, num_states, 1> x0;
    Eigen::Matrix<double, num_states, 1> xRef;
    // preview horizon
    int mpcWindow;

    // allocate QP problem matrices and vectors
    Eigen::SparseMatrix<double> hessian;
    Eigen::VectorXd gradient;
    Eigen::SparseMatrix<double> linearMatrix;
    Eigen::VectorXd lowerBound;
    Eigen::VectorXd upperBound;

    // controller input and QPSolution vector
    Eigen::VectorXd ctr;
    Eigen::VectorXd QPSolution;

};

#endif //_mpccontroller_hpp_
