// Pinocchio IK for ik_walk's virtual ankle targets (not URDF sole poses).
// Link with pinocchio::pinocchio_default. Define IK_WALK_PINOCCHIO_TEST
// only for a standalone offline test. No ROS or motor output.
#include "pinocchio_solver.hpp"
#include <pinocchio/multibody.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <Eigen/Cholesky>
#include <algorithm>
#include <array>
#include <cmath>

namespace ik_walk_pinocchio {
namespace {
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
constexpr double rad = 0.017453292519943295;
constexpr double link = 0.140;

// Yaw is prescribed. The remaining position DOFs are roll, pitch, knee.
// Both legs share this model in their respective hip frames.
pinocchio::Model make_model()
{
    pinocchio::Model m;
    const auto identity = pinocchio::SE3::Identity();
    const pinocchio::SE3 down(Mat::Identity(), Vec(0, 0, -link));
    auto roll = m.addJoint(0, pinocchio::JointModelRX(), identity, "hip_roll");
    auto pitch = m.addJoint(roll, pinocchio::JointModelRY(), identity, "hip_pitch");
    auto knee = m.addJoint(pitch, pinocchio::JointModelRY(), down, "knee_pitch");
    m.addFrame(pinocchio::Frame("ankle", knee, 0, down, pinocchio::OP_FRAME));
    return m;
}

struct Solver {
    pinocchio::Model model = make_model();
    pinocchio::Data data{model};
    pinocchio::FrameIndex ankle = model.getFrameId("ankle");
    Eigen::Matrix<double, 6, Eigen::Dynamic> jac{6, 3};
    std::array<Vec, 2> seed{Vec(0, -0.4, 0.8), Vec(0, -0.4, 0.8)};

    bool leg(double x, double y, double z, double yaw_deg, double roll_deg,
             Vec &q, double *out)
    {
        const double yaw = yaw_deg * rad;
        const Vec goal = Eigen::AngleAxisd(-yaw, Vec::UnitZ()) * (Vec(x,y,z) * 0.001);
        if (!goal.allFinite() || !std::isfinite(roll_deg) || z >= 0 ||
            goal.norm() > 2 * link + 1e-12)
            return false;

        for (int i = 0; i < 40; ++i) {
            pinocchio::computeJointJacobians(model, data, q);
            const Vec error = goal - pinocchio::updateFramePlacement(model, data, ankle).translation();
            if (error.norm() < 1e-6) {
                // Match InvLegAngle conventions, including the ankle roll sign.
                out[0] = yaw;
                out[1] = q[0];
                out[2] = q[1];
                out[3] = q[2];
                out[4] = -q[1] - q[2];
                out[5] = q[0] + roll_deg * rad;
                return true;
            }
            jac.setZero();
            pinocchio::getFrameJacobian(model, data, ankle, pinocchio::LOCAL_WORLD_ALIGNED, jac);
            const Mat J = jac.topRows<3>();
            // Damped least squares, metres and radians. Limit each iteration.
            const Mat A = J * J.transpose() + 1e-6 * Mat::Identity();
            const Vec dq = J.transpose() * A.ldlt().solve(error);
            if (!dq.allFinite()) return false;
            q += dq / std::max(1.0, dq.norm() / 0.25);
            q[2] = std::clamp(q[2], 1e-4, 3.141592653589793);
        }
        return false;
    }
};
} // namespace

// Inputs: right then left, pelvis-frame mm and degrees, then right/left
// ankle roll offsets in degrees (zero for walking). Output: left then right,
// 12 radians before balance/motor corrections. Failure leaves output unchanged.
bool solve(double xr, double yr, double zr, double yaw_r,
           double xl, double yl, double zl, double yaw_l,
           double roll_r, double roll_l, double (&angles)[12])
{
    static thread_local Solver solver;
    auto next = solver.seed;
    double result[12];
    if (!solver.leg(xl, yl - 45, zl, yaw_l, roll_l, next[0], result) ||
        !solver.leg(xr, yr + 45, zr, yaw_r, roll_r, next[1], result + 6))
        return false;
    solver.seed = next;
    std::copy_n(result, 12, angles);
    return true;
}
} // namespace ik_walk_pinocchio

#ifdef IK_WALK_PINOCCHIO_TEST
#include <iostream>
int main()
{
    double angles[12]{};
    if (!ik_walk_pinocchio::solve(0,-45,-257,0, 0,45,-257,0, 0,0,angles))
        return 1;
    for (double a : angles) std::cout << a << ' ';
    std::cout << '\n';
    return 0;
}
#endif
