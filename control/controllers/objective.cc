#include "control/controllers/objective.h"

namespace kalki {

namespace {
Eigen::MatrixXd CholeskyDecompositionInverse(const Eigen::MatrixXd &matrix) {
  return matrix.llt().solve(
      Eigen::MatrixXd::Identity(matrix.rows(), matrix.cols()));
}

Eigen::MatrixXd SvdDecompositionInverse(const Eigen::MatrixXd &matrix,
                                        const double svd_min = 0.001,
                                        const double svd_range = 0.000005) {
  Eigen::MatrixXd invSigma =
      Eigen::MatrixXd::Zero(matrix.cols(), matrix.rows());
  Eigen::JacobiSVD<Eigen::MatrixXd> svdHolder;
  svdHolder.compute(matrix, Eigen::ComputeFullU | Eigen::ComputeFullV);

  const Eigen::VectorXd &singular_values = svdHolder.singularValues();
  for (int i = 0; i < singular_values.size(); i++) {
    if (singular_values(i) > svd_min + svd_range) {
      invSigma(i, i) = 1.0 / singular_values(i);
    } else {
      if (singular_values(i) < svd_min) {
        invSigma(i, i) = 0;
      } else {
        auto ratio = (singular_values(i) - svd_min) / svd_range;
        invSigma(i, i) = ratio / singular_values(i);
      }
    }
  }
  return svdHolder.matrixV() * invSigma * svdHolder.matrixU().transpose();
}

} // namespace

void Objective::initialize(const ObjectiveParameters &params,
                           drake::multibody::MultibodyPlant<double> *plant) {
  plant_ = plant;
  task_params_ = params;
}

void Objective::updateTaskspaceDynamics(
    drake::systems::Context<double> &plant_context) {
  const int v_dim = plant_->num_velocities();
  projected_jacobian_ = stacked_jacobian_ * nullspace_parent_.transpose();
  Eigen::MatrixXd mass_matrix = Eigen::MatrixXd::Zero(v_dim, v_dim);
  plant_->CalcMassMatrix(plant_context, &mass_matrix);

  const auto &mass_matrix_inverse = CholeskyDecompositionInverse(mass_matrix);

  taskspace_inertia_inverse_ = projected_jacobian_ * mass_matrix_inverse *
                               projected_jacobian_.transpose();
  taskspace_inertia_ = SvdDecompositionInverse(taskspace_inertia_inverse_);

  projected_jacobian_inv_ = mass_matrix_inverse *
                            projected_jacobian_.transpose() *
                            taskspace_inertia_;

  nullspace_ =
      Eigen::MatrixXd::Identity(plant_->num_velocities(),
                                plant_->num_velocities()) -
      stacked_jacobian_.transpose() * projected_jacobian_inv_.transpose();
}

} // namespace kalki