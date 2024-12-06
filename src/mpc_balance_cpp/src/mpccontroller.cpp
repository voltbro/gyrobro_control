#include "mpc_balance_cpp/mpccontroller.hpp"

MPCController::MPCController()
{

    // // -------------------
    // // Set Physical params
    // // -------------------
    // double Ts = 0.002;

    // double g = 9.81;

    // // Wheel parameters
    // double m = 0.977;						// wheel weight [kg]
    // double hw = 0.045;           // wheel width [m]
    // double Rw = 0.0795;						// wheel radius [m]

    // // Body parameters
    // double M = 4.414;                       // body weight [kg]
    // double W = 0.37;						// body width [m]
    // double D = 0.09;					    // body depth [m]
    // double h = 0.4;						// body height [m]

    // double fm = 0.0022;					    // friction coefficient between body & DC motor
    // double fw = 0.011;          			    // friction coefficient between wheel & floor

    // // Motors parameters
    // double M_stator = 0.548;
    // double R_stator = 0.0493;                // stator radius [m]
    // double hw_stator = 0.02;
    // double Jm = 0.00001;						// DC motor inertia moment [kgm**2]
    // double Rm = 0.4; //0.8 // motor resistance
    // double n = 1.0;							// Gear ratio
    // double Kt = 0.42; // Motor torque constant
    // double Kb = 0.37;

    // // -------------------
    // // Create dynamical model
    // // -------------------
    // MatrixXd AA;
    // MatrixXd BB;
    // MatrixXd CC;
    // // GyrobroDynamics dyn(Ts);
    // GyrobroDynamics dyn;
    // dyn.set_timestep(Ts);
    // dyn.set_physical_params(g, m, hw, Rw, M, W, D, h, fm, fw, M_stator, R_stator, hw_stator, Rm, Jm, Kt, Kb, n);
    // dyn.ss_model(AA, BB, CC);

    // // convert to discrete form
    // auto [A, B] = ss::c2d(AA, BB, Ts);
    // Ad = A;
    // Bd = B;

    // cout << "------A------" << endl;
    // cout << Ad << endl;
    // cout << "-------------" << endl << endl;
    // cout << "------B------" << endl;
    // cout << Bd << endl;
    // cout << "-------------" << endl;

    // // set the preview window
    // mpcWindow = phor;

    // // set the initial and the desired states
    // x0 << 0, 0, 0, 0, 0, 0, 0;
    // xRef << 0, 0, 0, 0, 0, 0, 0;

    // // // inequality constraints
    // // uMax << maxVoltage, maxVoltage;
    // // uMin << -maxVoltage, -maxVoltage;
    // // xMax << OsqpEigen::INFTY, OsqpEigen::INFTY, maxPsi, OsqpEigen::INFTY, OsqpEigen::INFTY, OsqpEigen::INFTY, OsqpEigen::INFTY;
    // // xMin << -OsqpEigen::INFTY, -OsqpEigen::INFTY, -maxPsi, -OsqpEigen::INFTY, -OsqpEigen::INFTY, -OsqpEigen::INFTY, -OsqpEigen::INFTY;

    // // // weight matrices
    // // Q.diagonal() << 1, 300, 100, 16, 10, 500, 50;
    // // R.diagonal() << 1.0, 1.0;

    // // cast the MPC problem as QP problem
    // castMPCToQPHessian(Q, R, mpcWindow, hessian);
    // castMPCToQPGradient(Q, xRef, mpcWindow, gradient);
    // castMPCToQPConstraintMatrix(Ad, Bd, mpcWindow, linearMatrix);
    // castMPCToQPConstraintVectors(xMax, xMin, uMax, uMin, x0, mpcWindow, lowerBound, upperBound);

    // // instantiate the solver
    // // OsqpEigen::Solver solver;

    // // settings
    // solver.settings()->setVerbosity(true);
    // solver.settings()->setWarmStart(true);

    // // set the initial data of the QP solver
    // solver.data()->setNumberOfVariables(num_states * (mpcWindow + 1) + num_inputs * mpcWindow);
    // solver.data()->setNumberOfConstraints(2 * num_states * (mpcWindow + 1) + num_inputs * mpcWindow);
    // if (!solver.data()->setHessianMatrix(hessian))
    //     return;
    // if (!solver.data()->setGradient(gradient))
    //     return;
    // if (!solver.data()->setLinearConstraintsMatrix(linearMatrix))
    //     return;
    // if (!solver.data()->setLowerBound(lowerBound))
    //     return;
    // if (!solver.data()->setUpperBound(upperBound))
    //     return;

    // // instantiate the solver
    // if (!solver.initSolver())
    //     return;

}

void MPCController::initMPC()
{
    // cout << "------Q------" << endl << endl;
    // cout << Q.toDenseMatrix() << endl;
    // cout << "-------------" << endl << endl;
    // cout << "------R------" << endl << endl;
    // cout << R.toDenseMatrix() << endl;
    // cout << "-------------" << endl << endl;
    // cout << "----uMax-----" << endl;
    // cout << uMax << endl;
    // cout << "-------------" << endl << endl;
    // cout << "----uMin-----" << endl;
    // cout << uMin << endl;
    // set the preview window
    // mpcWindow = phor;

    // set the initial and the desired states
    x0 << 0, 0, 0, 0, 0, 0, 0;
    xRef << 0, 0, 0, 0, 0, 0, 0;

    // // inequality constraints
    // uMax << maxVoltage, maxVoltage;
    // uMin << -maxVoltage, -maxVoltage;
    // xMax << OsqpEigen::INFTY, OsqpEigen::INFTY, maxPsi, OsqpEigen::INFTY, OsqpEigen::INFTY, OsqpEigen::INFTY, OsqpEigen::INFTY;
    // xMin << -OsqpEigen::INFTY, -OsqpEigen::INFTY, -maxPsi, -OsqpEigen::INFTY, -OsqpEigen::INFTY, -OsqpEigen::INFTY, -OsqpEigen::INFTY;

    // // weight matrices
    // Q.diagonal() << 1, 300, 100, 16, 10, 500, 50;
    // R.diagonal() << 1.0, 1.0;

    // cast the MPC problem as QP problem
    castMPCToQPHessian(Q, R, mpcWindow, hessian);
    castMPCToQPGradient(Q, xRef, mpcWindow, gradient);
    castMPCToQPConstraintMatrix(Ad, Bd, mpcWindow, linearMatrix);
    castMPCToQPConstraintVectors(xMax, xMin, uMax, uMin, x0, mpcWindow, lowerBound, upperBound);

    // instantiate the solver
    // OsqpEigen::Solver solver;

    // settings
    solver.settings()->setLinearSystemSolver(1);
    solver.settings()->setVerbosity(false);
    solver.settings()->setWarmStart(true);
    solver.settings()->setMaxIteration(30);
    solver.settings()->setAbsoluteTolerance(1e-3); // eps_abs
    solver.settings()->setRelativeTolerance(1e-3); // eps_rel
    solver.settings()->setAdaptiveRho(false);
    solver.settings()->setRho(0.01);
    // solver.settings()->setCheckTermination(10);
    solver.settings()->setTimeLimit(0.0015);



    // set the initial data of the QP solver
    solver.data()->setNumberOfVariables(num_states * (mpcWindow + 1) + num_inputs * mpcWindow);
    solver.data()->setNumberOfConstraints(2 * num_states * (mpcWindow + 1) + num_inputs * mpcWindow);
    if (!solver.data()->setHessianMatrix(hessian))
        return;
    if (!solver.data()->setGradient(gradient))
        return;
    if (!solver.data()->setLinearConstraintsMatrix(linearMatrix))
        return;
    if (!solver.data()->setLowerBound(lowerBound))
        return;
    if (!solver.data()->setUpperBound(upperBound))
        return;

    // instantiate the solver
    if (!solver.initSolver())
        return;

    cout << "Inited" << endl;
}

int MPCController::solve(VectorXd x0)
{
    // update the constraint bound
    updateConstraintVectors(x0, lowerBound, upperBound);
    if (!solver.updateBounds(lowerBound, upperBound))
        return 1;
    // solve the QP problem
    if (solver.solveProblem() != OsqpEigen::ErrorExitFlag::NoError)
        return 1;
    // get the controller input
    QPSolution = solver.getSolution();
    ctr = QPSolution.block(num_states * (mpcWindow + 1), 0, num_inputs, 1);
    // // save data into file
    // auto x0Data = x0.data();
    // cout << QPSolution << endl;
    // cout << "---------------" << endl;
    return 0;
}

VectorXd MPCController::get_solution()
{
    return ctr;
}

void MPCController::set_x_ref(VectorXd x_ref)
{
    castMPCToQPGradient(Q, x_ref, mpcWindow, gradient);
    solver.updateGradient(gradient);
}

void MPCController::set_timestep(double Ts)
{
    this->Ts = Ts;
}

void MPCController::set_horizon(double horizon)
{
    mpcWindow = horizon;
}

void MPCController::set_model_params(double g,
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
							double n)
{
    // -------------------
    // Create dynamical model
    // -------------------
    MatrixXd AA;
    MatrixXd BB;
    MatrixXd CC;
    // GyrobroDynamics dyn(Ts);
    GyrobroDynamics dyn;
    dyn.set_timestep(Ts);
    dyn.set_physical_params(g, m, hw, Rw, M, W, D, h, fm, fw, M_stator, R_stator, hw_stator, Rm, Jm, Kt, Kb, n);
    dyn.ss_model(AA, BB, CC);

    // convert to discrete form
    auto [A, B] = ss::c2d(AA, BB, Ts);
    Ad = A;
    Bd = B;

    cout << "------A------" << endl;
    cout << Ad << endl;
    cout << "-------------" << endl << endl;
    cout << "------B------" << endl;
    cout << Bd << endl;
    cout << "-------------" << endl << endl;
}

void MPCController::set_weights(Eigen::VectorXd Q, Eigen::VectorXd R)
{
    // weight matrices
    this->Q.diagonal() = Q;
    this->R.diagonal() = R;
}

void MPCController::update_weights(Eigen::VectorXd Q, Eigen::VectorXd R)
{
    this->Q.diagonal() = Q;
    this->R.diagonal() = R;
    castMPCToQPHessian(this->Q, this->R, mpcWindow, hessian);
    // solver.data()->updateHessianMatrix(hessian);
    solver.updateHessianMatrix(hessian);
}

void MPCController::set_constraints(Eigen::Matrix<double, num_states, 1> xMax,
                        Eigen::Matrix<double, num_states, 1> xMin,
                        Eigen::Matrix<double, num_inputs, 1> uMax,
                        Eigen::Matrix<double, num_inputs, 1> uMin)
{
    // inequality constraints
    // uMax << maxVoltage, maxVoltage;
    // uMin << -maxVoltage, -maxVoltage;
    // xMax << OsqpEigen::INFTY, OsqpEigen::INFTY, maxPsi, OsqpEigen::INFTY, OsqpEigen::INFTY, OsqpEigen::INFTY, OsqpEigen::INFTY;
    // xMin << -OsqpEigen::INFTY, -OsqpEigen::INFTY, -maxPsi, -OsqpEigen::INFTY, -OsqpEigen::INFTY, -OsqpEigen::INFTY, -OsqpEigen::INFTY;
    this->xMax = xMax;
    this->xMin = xMin;
    this->uMax = uMax;
    this->uMin = uMin;
}

void MPCController::castMPCToQPHessian(const Eigen::DiagonalMatrix<double, num_states>& Q,
                        const Eigen::DiagonalMatrix<double, num_inputs>& R,
                        int mpcWindow,
                        Eigen::SparseMatrix<double>& hessianMatrix)
{

    hessianMatrix.resize(num_states * (mpcWindow + 1) + num_inputs * mpcWindow,
                         num_states * (mpcWindow + 1) + num_inputs * mpcWindow);

    // populate hessian matrix
    for (int i = 0; i < num_states * (mpcWindow + 1) + num_inputs * mpcWindow; i++)
    {
        if (i < num_states * (mpcWindow + 1))
        {
            int posQ = i % num_states;
            float value = Q.diagonal()[posQ];
            if (value != 0)
                hessianMatrix.insert(i, i) = value;
        } else
        {
            int posR = i % num_inputs;
            float value = R.diagonal()[posR];
            if (value != 0)
                hessianMatrix.insert(i, i) = value;
        }
    }
}

void MPCController::castMPCToQPGradient(const Eigen::DiagonalMatrix<double, num_states>& Q,
                         const Eigen::Matrix<double, num_states, 1>& xRef,
                         int mpcWindow,
                         Eigen::VectorXd& gradient)
{

    Eigen::Matrix<double, num_states, 1> Qx_ref;
    Qx_ref = Q * (-xRef);

    // populate the gradient vector
    gradient = Eigen::VectorXd::Zero(num_states * (mpcWindow + 1) + num_inputs * mpcWindow, 1);
    for (int i = 0; i < num_states * (mpcWindow + 1); i++)
    {
        int posQ = i % num_states;
        float value = Qx_ref(posQ, 0);
        gradient(i, 0) = value;
    }
}

void MPCController::castMPCToQPConstraintMatrix(const Eigen::Matrix<double, num_states, num_states>& dynamicMatrix,
                                 const Eigen::Matrix<double, num_states, num_inputs>& controlMatrix,
                                 int mpcWindow,
                                 Eigen::SparseMatrix<double>& constraintMatrix)
{
    constraintMatrix.resize(num_states * (mpcWindow + 1) + num_states * (mpcWindow + 1) + num_inputs * mpcWindow,
                            num_states * (mpcWindow + 1) + num_inputs * mpcWindow);

    // populate linear constraint matrix
    for (int i = 0; i < num_states * (mpcWindow + 1); i++)
    {
        constraintMatrix.insert(i, i) = -1;
    }

    for (int i = 0; i < mpcWindow; i++)
        for (int j = 0; j < num_states; j++)
            for (int k = 0; k < num_states; k++)
            {
                float value = dynamicMatrix(j, k);
                if (value != 0)
                {
                    constraintMatrix.insert(num_states * (i + 1) + j, num_states * i + k) = value;
                }
            }

    for (int i = 0; i < mpcWindow; i++)
        for (int j = 0; j < num_states; j++)
            for (int k = 0; k < num_inputs; k++)
            {
                float value = controlMatrix(j, k);
                if (value != 0)
                {
                    constraintMatrix.insert(num_states * (i + 1) + j, num_inputs * i + k + num_states * (mpcWindow + 1))
                        = value;
                }
            }

    for (int i = 0; i < num_states * (mpcWindow + 1) + num_inputs * mpcWindow; i++)
    {
        constraintMatrix.insert(i + (mpcWindow + 1) * num_states, i) = 1;
    }
}

void MPCController::castMPCToQPConstraintVectors(const Eigen::Matrix<double, num_states, 1>& xMax,
                                  const Eigen::Matrix<double, num_states, 1>& xMin,
                                  const Eigen::Matrix<double, num_inputs, 1>& uMax,
                                  const Eigen::Matrix<double, num_inputs, 1>& uMin,
                                  const Eigen::Matrix<double, num_states, 1>& x0,
                                  int mpcWindow,
                                  Eigen::VectorXd& lowerBound,
                                  Eigen::VectorXd& upperBound)
{
    // evaluate the lower and the upper inequality vectors
    Eigen::VectorXd lowerInequality
        = Eigen::MatrixXd::Zero(num_states * (mpcWindow + 1) + num_inputs * mpcWindow, 1);
    Eigen::VectorXd upperInequality
        = Eigen::MatrixXd::Zero(num_states * (mpcWindow + 1) + num_inputs * mpcWindow, 1);
    for (int i = 0; i < mpcWindow + 1; i++)
    {
        lowerInequality.block(num_states * i, 0, num_states, 1) = xMin;
        upperInequality.block(num_states * i, 0, num_states, 1) = xMax;
    }
    for (int i = 0; i < mpcWindow; i++)
    {
        lowerInequality.block(num_inputs * i + num_states * (mpcWindow + 1), 0, num_inputs, 1) = uMin;
        upperInequality.block(num_inputs * i + num_states * (mpcWindow + 1), 0, num_inputs, 1) = uMax;
    }

    // evaluate the lower and the upper equality vectors
    Eigen::VectorXd lowerEquality = Eigen::MatrixXd::Zero(num_states * (mpcWindow + 1), 1);
    Eigen::VectorXd upperEquality;
    lowerEquality.block(0, 0, num_states, 1) = -x0;
    upperEquality = lowerEquality;
    lowerEquality = lowerEquality;

    // merge inequality and equality vectors
    lowerBound = Eigen::MatrixXd::Zero(2 * num_states * (mpcWindow + 1) + num_inputs * mpcWindow, 1);
    lowerBound << lowerEquality, lowerInequality;

    upperBound = Eigen::MatrixXd::Zero(2 * num_states * (mpcWindow + 1) + num_inputs * mpcWindow, 1);
    upperBound << upperEquality, upperInequality;
}

void MPCController::updateConstraintVectors(const Eigen::Matrix<double, num_states, 1>& x0,
                             Eigen::VectorXd& lowerBound,
                             Eigen::VectorXd& upperBound)
{
    lowerBound.block(0, 0, num_states, 1) = -x0;
    upperBound.block(0, 0, num_states, 1) = -x0;
}

double MPCController::getErrorNorm(const Eigen::Matrix<double, num_states, 1>& x, const Eigen::Matrix<double, num_states, 1>& xRef)
{
    // evaluate the error
    Eigen::Matrix<double, num_states, 1> error = x - xRef;

    // return the norm
    return error.norm();
}
