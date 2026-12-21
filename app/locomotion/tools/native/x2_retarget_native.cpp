#include "x2_retarget_native.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

static_assert(sizeof(int) == 4, "The native ABI requires int32 indices");
static_assert(sizeof(mjtNum) == sizeof(double), "The native ABI requires double MuJoCo");

namespace {

class NumericalError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

void require(bool condition, const char* message) {
  if (!condition) throw std::invalid_argument(message);
}

void finite(const double* values, size_t count, const char* message) {
  require(values != nullptr, "null floating-point input/output pointer");
  for (size_t i = 0; i < count; ++i) {
    if (!std::isfinite(values[i])) throw NumericalError(message);
  }
}

void scalar_finite(double value, const char* message) {
  if (!std::isfinite(value)) throw NumericalError(message);
}

template <typename Operation>
int boundary(Operation operation, char* error, size_t capacity) noexcept {
  if (error && capacity) error[0] = '\0';
  try {
    operation();
    return X2_NATIVE_OK;
  } catch (const std::invalid_argument& exception) {
    if (error && capacity) std::snprintf(error, capacity, "%s", exception.what());
    return X2_NATIVE_INVALID_INPUT;
  } catch (const NumericalError& exception) {
    if (error && capacity) std::snprintf(error, capacity, "%s", exception.what());
    return X2_NATIVE_NUMERICAL_ERROR;
  } catch (const std::exception& exception) {
    if (error && capacity) std::snprintf(error, capacity, "%s", exception.what());
    return X2_NATIVE_INTERNAL_ERROR;
  } catch (...) {
    if (error && capacity) std::snprintf(error, capacity, "unknown native exception");
    return X2_NATIVE_INTERNAL_ERROR;
  }
}

struct NativeContext {
  struct ModelDeleter { void operator()(mjModel* model) const { mj_deleteModel(model); } };
  struct DataDeleter { void operator()(mjData* data) const { mj_deleteData(data); } };
  std::unique_ptr<mjModel, ModelDeleter> model;
  std::unique_ptr<mjData, DataDeleter> data;
};

NativeContext& context(void* handle) {
  require(handle != nullptr, "null native model handle");
  return *static_cast<NativeContext*>(handle);
}

void multiply_rotation_transpose(const double* left, const double* right, double* out) {
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      out[3*i+j] = left[3*i]*right[3*j] + left[3*i+1]*right[3*j+1]
                    + left[3*i+2]*right[3*j+2];
    }
  }
}

// Markley's matrix-to-quaternion construction, followed by the principal
// rotation-vector map. The frame matrices are products of MuJoCo rotations.
// Canonical quaternion signs keep the zero/near-pi branch well defined.
void rotation_vector(const double* matrix, double* out) {
  const double trace = matrix[0] + matrix[4] + matrix[8];
  const double candidates[4] = {matrix[0], matrix[4], matrix[8], trace};
  int choice = 0;
  for (int i = 1; i < 4; ++i) if (candidates[i] > candidates[choice]) choice = i;
  double q[4] = {0., 0., 0., 0.};  // xyzw
  if (choice == 3) {
    q[0] = matrix[7] - matrix[5];
    q[1] = matrix[2] - matrix[6];
    q[2] = matrix[3] - matrix[1];
    q[3] = 1. + trace;
  } else {
    const int i = choice, j = (i+1)%3, k = (j+1)%3;
    q[i] = 1. - trace + 2.*matrix[3*i+i];
    q[j] = matrix[3*j+i] + matrix[3*i+j];
    q[k] = matrix[3*k+i] + matrix[3*i+k];
    q[3] = matrix[3*k+j] - matrix[3*j+k];
  }
  const double norm = std::sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
  if (!(norm > 0.) || !std::isfinite(norm)) throw NumericalError("invalid orientation matrix");
  for (double& value : q) value /= norm;
  if (q[3] < 0. || (q[3] == 0. && (q[0] < 0. || (q[0] == 0. &&
      (q[1] < 0. || (q[1] == 0. && q[2] < 0.)))))) {
    for (double& value : q) value = -value;
  }
  const double sine = std::sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2]);
  const double angle = 2.*std::atan2(sine, q[3]);
  const double angle2 = angle*angle;
  const double scale = angle <= 1e-3
      ? 2. + angle2/12. + 7.*angle2*angle2/2880.
      : angle/std::sin(angle/2.);
  for (int i = 0; i < 3; ++i) out[i] = scale*q[i];
  finite(out, 3, "nonfinite orientation residual");
}

void so3_left_jacobian_inverse(const double* v, double* out) {
  const double x = v[0], y = v[1], z = v[2];
  const double xx = x*x, yy = y*y, zz = z*z, squared = xx+yy+zz;
  scalar_finite(squared, "nonfinite orientation Jacobian");
  double coefficient;
  if (squared < 1e-10) coefficient = 1./12. + squared/720. + squared*squared/30240.;
  else {
    const double angle = std::sqrt(squared);
    coefficient = (1. - angle/(2.*std::tan(angle/2.)))/squared;
  }
  const double cx = coefficient*x, cy = coefficient*y;
  out[0] = 1. - coefficient*(yy+zz); out[1] = cx*y + .5*z; out[2] = cx*z - .5*y;
  out[3] = cx*y - .5*z; out[4] = 1. - coefficient*(xx+zz); out[5] = cy*z + .5*x;
  out[6] = cx*z + .5*y; out[7] = cy*z - .5*x; out[8] = 1. - coefficient*(xx+yy);
}

class FrameProblem {
 public:
  FrameProblem(NativeContext& owner, const X2NativeFrame& input)
      : model(owner.model.get()), data(owner.data.get()), frame(input) {
    require(frame.nactive > 0 && frame.nactive <= model->nv-6, "invalid active joint count");
    require(frame.nregularizers == 1 || frame.nregularizers == 3, "expected one or three regularizers");
    require(frame.nleft_samples > 0 && frame.nleft_samples <= 10000 &&
            frame.nright_samples > 0 && frame.nright_samples <= 10000, "invalid foot sample counts");
    n = frame.nactive + 3;
    rows = 38 + frame.nactive*frame.nregularizers;
    require(frame.active_qpos && frame.variable_dofs && frame.feet && frame.landmarks,
            "null native frame index array");
    require(frame.variable_dofs[0] == 0 && frame.variable_dofs[1] == 1 &&
            frame.variable_dofs[2] == 2, "root translation must lead variable DOFs");
    for (int i = 0; i < frame.nactive; ++i) {
      const int qpos = frame.active_qpos[i], dof = frame.variable_dofs[3+i];
      require(qpos >= 7 && qpos < model->nq && dof >= 6 && dof < model->nv,
              "active joint index outside model");
      bool matched = false;
      for (int joint = 1; joint < model->njnt; ++joint) {
        if (model->jnt_qposadr[joint] == qpos && model->jnt_dofadr[joint] == dof &&
            model->jnt_type[joint] == mjJNT_HINGE) matched = true;
      }
      require(matched, "active qpos/DOF pair does not identify a hinge joint");
      for (int previous = 0; previous < i; ++previous) {
        require(frame.active_qpos[previous] != qpos && frame.variable_dofs[3+previous] != dof,
                "duplicate active joint index");
      }
    }
    for (int side = 0; side < 2; ++side) check_body(frame.feet[side]);
    check_body(frame.torso);
    for (int point = 0; point < 6; ++point) check_body(frame.landmarks[point]);
    finite(frame.base, model->nq, "nonfinite frame base");
    double quaternion_norm = 0.;
    for (int i = 3; i < 7; ++i) quaternion_norm += frame.base[i]*frame.base[i];
    require(std::isfinite(quaternion_norm) && std::abs(std::sqrt(quaternion_norm)-1.) <= 1e-3,
            "frame root quaternion must be unit length");
    finite(frame.desired_root, 3, "nonfinite root target");
    finite(frame.target_feet, 6, "nonfinite foot target");
    finite(frame.target_foot_rot, 18, "nonfinite foot rotation target");
    finite(frame.target_torso_rot, 9, "nonfinite torso rotation target");
    finite(frame.target_landmarks, 18, "nonfinite landmark target");
    finite(frame.foot_weights, 2, "nonfinite foot weight");
    finite(frame.orientation_weights, 2, "nonfinite orientation weight");
    finite(frame.root_weights, 3, "nonfinite root weight");
    finite(frame.landmark_weights, 6, "nonfinite landmark weight");
    finite(frame.regularization_targets, frame.nregularizers*frame.nactive, "nonfinite regularization target");
    finite(frame.regularization_weights, frame.nregularizers, "nonfinite regularization weight");
    finite(frame.soles, 6, "nonfinite sole offset");
    finite(frame.left_samples, 3*frame.nleft_samples, "nonfinite left foot samples");
    finite(frame.right_samples, 3*frame.nright_samples, "nonfinite right foot samples");
    finite(frame.left_radii, frame.nleft_samples, "nonfinite left foot radii");
    finite(frame.right_radii, frame.nright_samples, "nonfinite right foot radii");
    scalar_finite(frame.clearance, "nonfinite foot clearance");
    for (int i = 0; i < frame.nleft_samples; ++i) require(frame.left_radii[i] >= 0., "negative foot radius");
    for (int i = 0; i < frame.nright_samples; ++i) require(frame.right_radii[i] >= 0., "negative foot radius");
    last_x.resize(n);
    position_jacobian.resize(3*model->nv);
    rotation_jacobian.resize(3*model->nv);
    centers[0].resize(3*frame.nleft_samples);
    centers[1].resize(3*frame.nright_samples);
    constant_jacobian.assign(rows*n, 0.);
    for (int i = 0; i < 3; ++i) constant_jacobian[(14+i)*n+i] = frame.root_weights[i];
    for (int block = 0; block < frame.nregularizers; ++block) {
      for (int i = 0; i < frame.nactive; ++i) {
        constant_jacobian[(38+block*frame.nactive+i)*n+3+i] = frame.regularization_weights[block];
      }
    }
  }

  void residual(const double* x, double* out) {
    set(x, false);
    for (int side = 0; side < 2; ++side) {
      for (int axis = 0; axis < 3; ++axis) {
        out[3*side+axis] = (feet[3*side+axis]-frame.target_feet[3*side+axis])*frame.foot_weights[side];
        out[6+3*side+axis] = orientation_errors[3*side+axis]*frame.orientation_weights[side];
      }
      out[12+side] = std::min(heights[side]-frame.clearance, 0.)*700.;
    }
    for (int axis = 0; axis < 3; ++axis) {
      out[14+axis] = (x[axis]-frame.desired_root[axis])*frame.root_weights[axis];
      out[17+axis] = orientation_errors[6+axis]*8.;
    }
    for (int landmark = 0; landmark < 6; ++landmark) {
      const double* position = data->xpos + 3*frame.landmarks[landmark];
      for (int axis = 0; axis < 3; ++axis) {
        out[20+3*landmark+axis] = (position[axis]-frame.target_landmarks[3*landmark+axis])
                               *frame.landmark_weights[landmark];
      }
    }
    for (int block = 0; block < frame.nregularizers; ++block) {
      for (int i = 0; i < frame.nactive; ++i) {
        out[38+block*frame.nactive+i] = (x[3+i]-frame.regularization_targets[block*frame.nactive+i])
                                      *frame.regularization_weights[block];
      }
    }
    finite(out, rows, "nonfinite bounded IK residual");
  }

  void jacobian(const double* x, double* out) {
    set(x, true);
    std::copy(constant_jacobian.begin(), constant_jacobian.end(), out);
    for (int side = 0; side < 2; ++side) {
      mj_jac(model, data, position_jacobian.data(), rotation_jacobian.data(), feet+3*side,
             frame.feet[side]);
      position_rows(out, 3*side, frame.foot_weights[side]);
      orientation_rows(out, 6+3*side, orientation_errors+3*side, frame.orientation_weights[side]);
      if (heights[side] < frame.clearance) {
        const int count = side == 0 ? frame.nleft_samples : frame.nright_samples;
        const double* radii = side == 0 ? frame.left_radii : frame.right_radii;
        double point[3] = {0., 0., 0.};
        int tied = 0;
        for (int sample = 0; sample < count; ++sample) {
          if (centers[side][3*sample+2]-radii[sample] <= heights[side]+1e-10) {
            for (int axis = 0; axis < 3; ++axis) point[axis] += centers[side][3*sample+axis];
            ++tied;
          }
        }
        if (tied == 0) throw NumericalError("missing lowest foot collision point");
        for (int axis = 0; axis < 3; ++axis) point[axis] = point[axis]/tied-feet[3*side+axis];
        for (int column = 0; column < n; ++column) {
          const int dof = frame.variable_dofs[column];
          out[(12+side)*n+column] = (position_jacobian[2*model->nv+dof]
              + point[1]*rotation_jacobian[dof] - point[0]*rotation_jacobian[model->nv+dof])*700.;
        }
      }
    }
    mj_jacBody(model, data, nullptr, rotation_jacobian.data(), frame.torso);
    orientation_rows(out, 17, orientation_errors+6, 8.);
    for (int landmark = 0; landmark < 6; ++landmark) {
      mj_jacBody(model, data, position_jacobian.data(), nullptr, frame.landmarks[landmark]);
      position_rows(out, 20+3*landmark, frame.landmark_weights[landmark]);
    }
    finite(out, rows*n, "nonfinite bounded IK Jacobian");
  }

  int n = 0;
  int rows = 0;

 private:
  void check_body(int body) const {
    require(body > 0 && body < model->nbody, "body ID outside model");
  }

  void set(const double* x, bool prepare_jacobian) {
    finite(x, n, "nonfinite IK variables");
    if (!has_x || !std::equal(last_x.begin(), last_x.end(), x)) {
      std::copy(frame.base, frame.base+model->nq, data->qpos);
      for (int i = 0; i < 3; ++i) data->qpos[i] = x[i];
      for (int i = 0; i < frame.nactive; ++i) data->qpos[frame.active_qpos[i]] = x[3+i];
      mj_kinematics(model, data);
      std::copy(x, x+n, last_x.begin());
      has_x = true;
      com_ready = false;
      for (int side = 0; side < 2; ++side) {
        const double* rotation = data->xmat + 9*frame.feet[side];
        const double* origin = data->xpos + 3*frame.feet[side];
        for (int axis = 0; axis < 3; ++axis) {
          feet[3*side+axis] = origin[axis];
          for (int k = 0; k < 3; ++k) feet[3*side+axis] += rotation[3*axis+k]*frame.soles[3*side+k];
        }
        const int count = side == 0 ? frame.nleft_samples : frame.nright_samples;
        const double* samples = side == 0 ? frame.left_samples : frame.right_samples;
        const double* radii = side == 0 ? frame.left_radii : frame.right_radii;
        heights[side] = std::numeric_limits<double>::infinity();
        for (int sample = 0; sample < count; ++sample) {
          for (int axis = 0; axis < 3; ++axis) {
            double position = origin[axis];
            for (int k = 0; k < 3; ++k) position += rotation[3*axis+k]*samples[3*sample+k];
            centers[side][3*sample+axis] = position;
          }
          heights[side] = std::min(heights[side], centers[side][3*sample+2]-radii[sample]);
        }
        double relative[9];
        multiply_rotation_transpose(rotation, frame.target_foot_rot+9*side, relative);
        rotation_vector(relative, orientation_errors+3*side);
      }
      double relative[9];
      multiply_rotation_transpose(data->xmat+9*frame.torso, frame.target_torso_rot, relative);
      rotation_vector(relative, orientation_errors+6);
    }
    if (prepare_jacobian && !com_ready) {
      mj_comPos(model, data);
      com_ready = true;
    }
  }

  void position_rows(double* out, int row, double weight) const {
    for (int axis = 0; axis < 3; ++axis) {
      for (int column = 0; column < n; ++column) {
        out[(row+axis)*n+column] = position_jacobian[axis*model->nv+frame.variable_dofs[column]]*weight;
      }
    }
  }

  void orientation_rows(double* out, int row, const double* error, double weight) const {
    double left[9];
    so3_left_jacobian_inverse(error, left);
    for (int axis = 0; axis < 3; ++axis) {
      for (int column = 0; column < n; ++column) {
        const int dof = frame.variable_dofs[column];
        double value = 0.;
        for (int k = 0; k < 3; ++k) value += left[3*axis+k]*rotation_jacobian[k*model->nv+dof];
        out[(row+axis)*n+column] = value*weight;
      }
    }
  }

  const mjModel* model;
  mjData* data;
  const X2NativeFrame& frame;
  bool has_x = false, com_ready = false;
  std::vector<double> last_x, position_jacobian, rotation_jacobian, constant_jacobian;
  std::vector<double> centers[2];
  double feet[6] = {}, heights[2] = {}, orientation_errors[9] = {};
};

struct QPResult {
  bool converged = false;
  bool factorization_failed = false;
  int iterations = 0;
};

class BoxQP {
 public:
  explicit BoxQP(int count)
      : n(count), proposal(n), direction(n), gradient_at_step(n), factor(n*n),
        rhs(n), free_solution(n), active(n), free_indices(n), down(n) {}

  QPResult solve(const double* hessian, const double* gradient, const double* lower,
                 const double* upper, double* step) {
    finite(hessian, n*n, "nonfinite bounded IK quadratic problem");
    finite(gradient, n, "nonfinite bounded IK quadratic problem");
    finite(lower, n, "nonfinite bounded IK quadratic problem");
    finite(upper, n, "nonfinite bounded IK quadratic problem");
    for (int i = 0; i < n; ++i) {
      require(lower[i] <= 0. && upper[i] >= 0. && lower[i] < upper[i],
              "bounded IK step must contain zero with nonempty bounds");
      step[i] = 0.;
      active[i] = 0;
      if (step[i] <= lower[i]+1e-12) active[i] = -1;
      if (step[i] >= upper[i]-1e-12) active[i] = 1;
    }
    QPResult result;
    for (int iteration = 0; iteration < 100; ++iteration) {
      result.iterations = iteration+1;
      int free_count = 0;
      for (int i = 0; i < n; ++i) if (active[i] == 0) free_indices[free_count++] = i;
      std::copy(step, step+n, proposal.begin());
      if (free_count > 0) {
        for (int i = 0; i < free_count; ++i) {
          const int row = free_indices[i];
          rhs[i] = -gradient[row];
          for (int column = 0; column < n; ++column) {
            if (active[column]) rhs[i] -= hessian[row*n+column]*step[column];
          }
          for (int j = 0; j < free_count; ++j) {
            // MuJoCo factors the lower triangle. Mirror the upper triangle
            // used by the Python SPD solve into the temporary factor.
            const int a = std::min(row, free_indices[j]);
            const int b = std::max(row, free_indices[j]);
            factor[i*free_count+j] = hessian[a*n+b];
          }
        }
        finite(rhs.data(), free_count, "nonfinite bounded IK quadratic RHS");
        const int rank = mju_cholFactor(factor.data(), free_count, 0.);
        bool valid_factor = rank == free_count;
        for (int i = 0; i < free_count; ++i) {
          if (!(factor[i*free_count+i] > 0.)) valid_factor = false;
          for (int j = 0; j < free_count; ++j) {
            if (!std::isfinite(factor[i*free_count+j])) valid_factor = false;
          }
        }
        // With mindiag=0 MuJoCo can leave a zero pivot (and subsequent NaN)
        // without lowering its reported rank. Treat this as the same singular
        // factorization fallback as LAPACK, never a successful QP or hard stop.
        if (!valid_factor) {
          result.factorization_failed = true;
          return result;
        }
        mju_cholSolve(free_solution.data(), factor.data(), rhs.data(), free_count);
        for (int i = 0; i < free_count; ++i) proposal[free_indices[i]] = free_solution[i];
      }
      finite(proposal.data(), n, "nonfinite bounded IK quadratic step");
      bool feasible = true;
      for (int i = 0; i < n; ++i) if (proposal[i] < lower[i] || proposal[i] > upper[i]) feasible = false;
      if (free_count == n && feasible) {
        std::copy(proposal.begin(), proposal.end(), step);
        result.converged = kkt(hessian, gradient, lower, upper, step);
        return result;
      }
      double alpha = std::numeric_limits<double>::infinity();
      int block = 0;
      for (int i = 0; i < n; ++i) {
        direction[i] = proposal[i]-step[i];
        down[i] = active[i] == 0 && proposal[i] < lower[i];
        double hit = std::numeric_limits<double>::infinity();
        if (down[i]) hit = (lower[i]-step[i])/direction[i];
        else if (active[i] == 0 && proposal[i] > upper[i]) hit = (upper[i]-step[i])/direction[i];
        if (hit < alpha) { alpha = hit; block = i; }
      }
      if (alpha < 1.) {
        for (int i = 0; i < n; ++i) step[i] = std::clamp(step[i]+std::max(0., alpha)*direction[i], lower[i], upper[i]);
        active[block] = down[block] ? -1 : 1;
        step[block] = down[block] ? lower[block] : upper[block];
        finite(step, n, "nonfinite blocked quadratic step");
        continue;
      }
      for (int i = 0; i < n; ++i) step[i] = std::clamp(proposal[i], lower[i], upper[i]);
      gradient_at(hessian, gradient, step);
      int release = 0;
      double maximum = violation(0);
      for (int i = 1; i < n; ++i) {
        if (violation(i) > maximum) { maximum = violation(i); release = i; }
      }
      if (maximum <= 1e-8) {
        result.converged = projected_kkt(lower, upper, step);
        return result;
      }
      active[release] = 0;
    }
    return result;
  }

 private:
  void gradient_at(const double* hessian, const double* gradient, const double* step) {
    mju_mulMatVec(gradient_at_step.data(), hessian, step, n, n);
    for (int i = 0; i < n; ++i) gradient_at_step[i] += gradient[i];
    finite(gradient_at_step.data(), n, "nonfinite quadratic KKT gradient");
  }
  double violation(int index) const {
    return active[index] == -1 ? -gradient_at_step[index]
        : active[index] == 1 ? gradient_at_step[index] : 0.;
  }
  bool projected_kkt(const double* lower, const double* upper, const double* step) const {
    double maximum = 0.;
    for (int i = 0; i < n; ++i) {
      const double g = gradient_at_step[i];
      if ((step[i] <= lower[i]+1e-10 && g > 0.) || (step[i] >= upper[i]-1e-10 && g < 0.)) continue;
      maximum = std::max(maximum, std::abs(g));
    }
    return maximum <= 1e-8;
  }
  bool kkt(const double* hessian, const double* gradient, const double* lower,
           const double* upper, const double* step) {
    gradient_at(hessian, gradient, step);
    return projected_kkt(lower, upper, step);
  }

  int n;
  std::vector<double> proposal, direction, gradient_at_step, factor, rhs, free_solution;
  std::vector<int> active, free_indices;
  std::vector<unsigned char> down;
};

void bounded_gauss_newton(FrameProblem& problem, const double* initial,
                         const double* lower, const double* upper,
                         const X2NativeOptions& options, double* out_x,
                         X2NativeSolveResult& result) {
  const int n = problem.n, rows = problem.rows;
  require(options.max_nfev >= 1, "bounded-gn requires positive function-evaluation budget");
  require(std::isfinite(options.ftol) && std::isfinite(options.xtol) && std::isfinite(options.gtol)
          && options.ftol >= 0. && options.xtol >= 0. && options.gtol >= 0., "invalid solver tolerances");
  finite(initial, n, "nonfinite bounded IK initial point");
  finite(lower, n, "nonfinite bounded IK lower bounds");
  finite(upper, n, "nonfinite bounded IK upper bounds");
  for (int i = 0; i < n; ++i) {
    require(lower[i] < upper[i] && initial[i] >= lower[i] && initial[i] <= upper[i],
            "bounded-gn requires a finite feasible initial point and nonempty bounds");
  }
  std::vector<double> x(initial, initial+n), residual(rows), next_residual(rows), jacobian(rows*n),
      hessian(n*n), gradient(n), regularized(n*n), delta_lower(n), delta_upper(n), step(n), trial(n);
  BoxQP quadratic(n);
  problem.residual(x.data(), residual.data());
  result = {};
  result.nfev = 1;
  result.cost = .5*mju_dot(residual.data(), residual.data(), rows);
  result.termination = X2_NATIVE_EVALUATION_BUDGET;
  scalar_finite(result.cost, "nonfinite bounded IK cost");
  double damping = 1e-5;
  bool refresh = true;
  while (result.nfev < options.max_nfev) {
    if (refresh) {
      problem.jacobian(x.data(), jacobian.data());
      ++result.njev;
      mju_sqrMatTD(hessian.data(), jacobian.data(), nullptr, rows, n);
      mju_mulMatTVec(gradient.data(), jacobian.data(), residual.data(), rows, n);
      finite(hessian.data(), n*n, "nonfinite bounded IK normal equations");
      finite(gradient.data(), n, "nonfinite bounded IK normal equations");
      double maximum = 0.;
      for (int i = 0; i < n; ++i) {
        if ((x[i] <= lower[i]+1e-10 && gradient[i] > 0.) ||
            (x[i] >= upper[i]-1e-10 && gradient[i] < 0.)) continue;
        maximum = std::max(maximum, std::abs(gradient[i]));
      }
      if (maximum <= options.gtol) {
        result.success = 1;
        result.termination = X2_NATIVE_PROJECTED_GRADIENT;
        break;
      }
    }
    std::copy(hessian.begin(), hessian.end(), regularized.begin());
    for (int i = 0; i < n; ++i) {
      regularized[i*n+i] += damping*std::max(hessian[i*n+i], 1e-6);
      delta_lower[i] = lower[i]-x[i];
      delta_upper[i] = upper[i]-x[i];
    }
    const QPResult qp = quadratic.solve(regularized.data(), gradient.data(), delta_lower.data(),
                                       delta_upper.data(), step.data());
    // Python increments QP iterations only after a successful factorization.
    if (qp.factorization_failed) {
      result.fallback_reason = X2_NATIVE_QUADRATIC_FACTORIZATION;
      result.termination = X2_NATIVE_NEEDS_TRF;
      break;
    }
    result.qp_iterations += qp.iterations;
    if (!qp.converged) {
      result.fallback_reason = X2_NATIVE_QUADRATIC_NOT_CONVERGED;
      result.termination = X2_NATIVE_NEEDS_TRF;
      break;
    }
    const double step_norm = std::sqrt(mju_dot(step.data(), step.data(), n));
    const double x_norm = std::sqrt(mju_dot(x.data(), x.data(), n));
    scalar_finite(step_norm, "nonfinite bounded IK step norm");
    scalar_finite(x_norm, "nonfinite bounded IK variable norm");
    if (step_norm < options.xtol*(options.xtol+x_norm)) {
      result.termination = X2_NATIVE_STALLED_STEP;
      break;
    }
    const double predicted = -mju_dot(gradient.data(), step.data(), n)
        -.5*mju_mulVecMatVec(step.data(), hessian.data(), step.data(), n);
    if (!std::isfinite(predicted) || predicted <= 0.) {
      result.fallback_reason = X2_NATIVE_NONPOSITIVE_PREDICTED_DECREASE;
      result.termination = X2_NATIVE_NEEDS_TRF;
      break;
    }
    for (int i = 0; i < n; ++i) trial[i] = std::clamp(x[i]+step[i], lower[i], upper[i]);
    problem.residual(trial.data(), next_residual.data());
    ++result.nfev;
    const double next_cost = .5*mju_dot(next_residual.data(), next_residual.data(), rows);
    scalar_finite(next_cost, "nonfinite bounded IK cost");
    const double decrease = result.cost-next_cost;
    const double ratio = decrease/predicted;
    scalar_finite(ratio, "nonfinite bounded IK decrease ratio");
    if (decrease > 0.) {
      const bool converged = decrease < options.ftol*result.cost && ratio > .25;
      x.swap(trial);
      residual.swap(next_residual);
      result.cost = next_cost;
      refresh = true;
      if (ratio > .75) damping = std::max(1e-12, damping*.25);
      if (converged) {
        result.success = 1;
        result.termination = X2_NATIVE_RELATIVE_COST;
        break;
      }
    } else {
      ++result.rejected_trials;
      damping *= 10.;
      refresh = false;
    }
  }
  std::copy(x.begin(), x.end(), out_x);
}

void preview_differences(const double* position, int frames, int joints, double* out) {
  const size_t count = size_t(frames)*joints;
  for (int frame = 0; frame < frames; ++frame) {
    const size_t start = size_t(frame)*joints;
    for (int joint = 0; joint < joints; ++joint) {
      const size_t i = start+joint;
      out[i] = position[i];
      double velocity = position[i];
      if (frame) velocity -= position[i-joints];
      out[count+i] = velocity;
      double acceleration = velocity;
      if (frame) acceleration -= out[count+i-joints];
      out[2*count+i] = acceleration;
    }
  }
}

void preview_banded_solve(const double* factor, int frames, int joints, double* rhs) {
  // L has two lower off-diagonals, stored exactly as scipy cholesky_banded.
  // Solve all joints together, with contiguous inner loops and no BLAS calls.
  // Oldest contribution first follows forward column substitution ordering.
  for (int frame = 0; frame < frames; ++frame) {
    const size_t start = size_t(frame)*joints;
    for (int joint = 0; joint < joints; ++joint) {
      const size_t i = start+joint;
      double value = rhs[i];
      if (frame > 1) value -= factor[2*frames+frame-2]*rhs[i-size_t(2)*joints];
      if (frame > 0) value -= factor[frames+frame-1]*rhs[i-joints];
      rhs[i] = value/factor[frame];
    }
  }
  for (int frame = frames-1; frame >= 0; --frame) {
    const size_t start = size_t(frame)*joints;
    for (int joint = 0; joint < joints; ++joint) {
      const size_t i = start+joint;
      double value = rhs[i];
      if (frame+1 < frames) value -= factor[frames+frame]*rhs[i+joints];
      if (frame+2 < frames) value -= factor[2*frames+frame]*rhs[i+size_t(2)*joints];
      rhs[i] = value/factor[frame];
    }
  }
}

void preview_fit(int frames, int joints, const double* reference,
                 const double* lower, const double* upper, const double* factor,
                 double rho, double* out_position, int& iterations, double& residual) {
  require(frames > 0 && frames <= std::numeric_limits<int>::max()/3 && joints > 0,
          "native preview requires positive frame/joint dimensions");
  const size_t count = size_t(frames)*joints;
  require(count <= std::numeric_limits<size_t>::max()/3,
          "native preview dimensions exceed addressable size");
  require(std::isfinite(rho) && rho > 0., "native preview rho must be finite and positive");
  finite(reference, count, "nonfinite native preview reference");
  finite(lower, 3*count, "nonfinite native preview lower bounds");
  finite(upper, 3*count, "nonfinite native preview upper bounds");
  finite(factor, size_t(3)*frames, "nonfinite native preview Cholesky factor");
  for (size_t i = 0; i < 3*count; ++i) require(lower[i] <= upper[i], "native preview bounds are inverted");
  for (int frame = 0; frame < frames; ++frame) {
    require(factor[frame] > 0., "native preview Cholesky diagonal must be positive");
  }
  std::vector<double> differences(3*count), projected(3*count), dual(3*count, 0.),
      shifted(3*count), transpose_velocity(count);
  preview_differences(reference, frames, joints, differences.data());
  finite(differences.data(), 3*count, "nonfinite native preview initial differences");
  for (size_t i = 0; i < 3*count; ++i) projected[i] = std::clamp(differences[i], lower[i], upper[i]);
  for (int iteration = 0; iteration < 500; ++iteration) {
    for (size_t i = 0; i < 3*count; ++i) shifted[i] = projected[i]-dual[i];
    // A.T*z = z_position + D.T*(z_velocity + D.T*z_acceleration).
    // Keep the Python operation ordering instead of expanding coefficients.
    for (int frame = 0; frame < frames; ++frame) {
      const size_t start = size_t(frame)*joints;
      for (int joint = 0; joint < joints; ++joint) {
        const size_t i = start+joint;
        double value = shifted[count+i]+shifted[2*count+i];
        if (frame+1 < frames) value -= shifted[2*count+i+joints];
        transpose_velocity[i] = value;
      }
    }
    for (int frame = 0; frame < frames; ++frame) {
      const size_t start = size_t(frame)*joints;
      for (int joint = 0; joint < joints; ++joint) {
        const size_t i = start+joint;
        double value = shifted[i]+transpose_velocity[i];
        if (frame+1 < frames) value -= transpose_velocity[i+joints];
        out_position[i] = reference[i]+rho*value;
      }
    }
    preview_banded_solve(factor, frames, joints, out_position);
    finite(out_position, count, "nonfinite native preview position");
    preview_differences(out_position, frames, joints, differences.data());
    residual = 0.;
    double change = 0.;
    for (size_t i = 0; i < 3*count; ++i) {
      const double value = std::clamp(differences[i]+dual[i], lower[i], upper[i]);
      const double primal = differences[i]-value;
      const double next_dual = dual[i]+primal;
      if (!std::isfinite(primal) || !std::isfinite(next_dual)) {
        throw NumericalError("nonfinite native preview ADMM residual/dual");
      }
      residual = std::max(residual, std::abs(primal));
      change = std::max(change, std::abs(value-projected[i]));
      projected[i] = value;
      dual[i] = next_dual;
    }
    iterations = iteration+1;
    if (residual < 1e-6 && change < 1e-6) break;
  }
}

double reference_braking_speed(double distance, double acceleration, double dt) {
  // Keep the Python array expression's arithmetic and causal order. In
  // particular, no continuous stopping-distance approximation is substituted.
  distance = std::max(distance, 0.);
  const double dv = acceleration*dt;
  const double n = std::floor((std::sqrt(1.+8.*distance/(dv*dt))-1.)/2.);
  return n*dv+(distance-dt*dv*n*(n+1.)/2.)/((n+1.)*dt);
}

void reference_project(int frames, int joints, const double* fitted, double dt,
                       const double* lower, const double* upper,
                       const double* velocity_limit, const double* acceleration,
                       const double* incoming_velocity, double* out_position) {
  require(frames > 0 && joints > 0, "native reference projection requires positive dimensions");
  require(size_t(frames) <= std::numeric_limits<size_t>::max()/size_t(joints),
          "native reference projection dimensions exceed addressable size");
  require(std::isfinite(dt) && dt > 0., "reference timestep must be finite and positive");
  const size_t count = size_t(frames)*joints;
  finite(fitted, count, "nonfinite fitted reference");
  finite(lower, joints, "nonfinite reference lower bounds");
  finite(upper, joints, "nonfinite reference upper bounds");
  finite(velocity_limit, joints, "nonfinite reference velocity limits");
  finite(acceleration, joints, "nonfinite reference acceleration limits");
  finite(incoming_velocity, joints, "nonfinite incoming reference velocity");
  for (int joint = 0; joint < joints; ++joint) {
    require(lower[joint] < upper[joint], "reference lower bounds must be below upper bounds");
    require(velocity_limit[joint] > 0. && acceleration[joint] > 0.,
            "reference velocity and acceleration limits must be positive");
    require(std::abs(incoming_velocity[joint]) <= velocity_limit[joint]+1e-8,
            "incoming reference velocity exceeds joint limits");
    require(fitted[joint] >= lower[joint]-1e-8 && fitted[joint] <= upper[joint]+1e-8,
            "initial reference pose exceeds joint limits; cannot preserve continuity");
  }
  std::vector<double> position(fitted, fitted+joints), velocity(incoming_velocity, incoming_velocity+joints);
  std::copy(fitted, fitted+joints, out_position);
  const double feedback = std::min(10., 1./dt);
  for (int frame = 1; frame < frames; ++frame) {
    for (int joint = 0; joint < joints; ++joint) {
      const size_t i = size_t(frame)*joints+joint;
      const double dv = acceleration[joint]*dt;
      const double low = std::max(std::max(-velocity_limit[joint], velocity[joint]-dv),
          -reference_braking_speed(position[joint]-lower[joint], acceleration[joint], dt));
      const double high = std::min(std::min(velocity_limit[joint], velocity[joint]+dv),
          reference_braking_speed(upper[joint]-position[joint], acceleration[joint], dt));
      if (!std::isfinite(low) || !std::isfinite(high)) {
        throw NumericalError("nonfinite native reference braking bounds");
      }
      require(low <= high+1e-8, "incoming reference cannot brake within position/acceleration limits");
      const double requested = (fitted[i]-fitted[i-joints])/dt
          +(fitted[i-joints]-position[joint])*feedback;
      scalar_finite(requested, "nonfinite native reference requested velocity");
      velocity[joint] = std::clamp(requested, low, std::max(low, high));
      position[joint] = position[joint]+velocity[joint]*dt;
      scalar_finite(position[joint], "nonfinite native reference projected position");
      out_position[i] = position[joint];
    }
  }
}

}  // namespace

extern "C" {

int x2_native_abi_version(void) { return X2_NATIVE_ABI_VERSION; }
size_t x2_native_frame_size(void) { return sizeof(X2NativeFrame); }
size_t x2_native_options_size(void) { return sizeof(X2NativeOptions); }
size_t x2_native_result_size(void) { return sizeof(X2NativeSolveResult); }
int x2_native_mujoco_header_version(void) { return mjVERSION_HEADER; }
int x2_native_mujoco_runtime_version(void) { return mj_version(); }

int x2_native_create(const char* xml_path, void** handle, int* nq, int* nv,
                     char* error, size_t error_capacity) {
  if (handle) *handle = nullptr;
  return boundary([&] {
    require(xml_path && xml_path[0] && handle && nq && nv, "invalid native model create arguments");
    require(mjVERSION_HEADER == mj_version(), "MuJoCo header/runtime version mismatch; rebuild native backend");
    auto owner = std::make_unique<NativeContext>();
    char load_error[2048] = {};
    owner->model.reset(mj_loadXML(xml_path, nullptr, load_error, sizeof(load_error)));
    if (!owner->model) throw std::invalid_argument(std::string("cannot load native MuJoCo model: ")+load_error);
    const mjModel* model = owner->model.get();
    require(model->njnt > 1 && model->jnt_type[0] == mjJNT_FREE && model->jnt_qposadr[0] == 0,
            "native retargeter expects a free root followed by hinge joints");
    for (int joint = 1; joint < model->njnt; ++joint) {
      require(model->jnt_type[joint] == mjJNT_HINGE,
              "native retargeter expects a free root followed by hinge joints");
    }
    owner->data.reset(mj_makeData(model));
    if (!owner->data) throw std::runtime_error("cannot allocate native MuJoCo data");
    *nq = model->nq;
    *nv = model->nv;
    *handle = owner.release();
  }, error, error_capacity);
}

void x2_native_destroy(void* handle) { delete static_cast<NativeContext*>(handle); }

int x2_native_evaluate(void* handle, const X2NativeFrame* frame, const double* x,
                       double* residual, double* jacobian,
                       char* error, size_t error_capacity) {
  return boundary([&] {
    require(frame && x && residual, "invalid native evaluate arguments");
    FrameProblem problem(context(handle), *frame);
    problem.residual(x, residual);
    if (jacobian) problem.jacobian(x, jacobian);
  }, error, error_capacity);
}

int x2_native_solve(void* handle, const X2NativeFrame* frame,
                    const double* initial, const double* lower, const double* upper,
                    const X2NativeOptions* options, double* out_x,
                    X2NativeSolveResult* result, char* error, size_t error_capacity) {
  if (result) *result = {};
  return boundary([&] {
    require(frame && initial && lower && upper && options && out_x && result,
            "invalid native solve arguments");
    FrameProblem problem(context(handle), *frame);
    bounded_gauss_newton(problem, initial, lower, upper, *options, out_x, *result);
  }, error, error_capacity);
}

int x2_native_box_qp(int n, const double* hessian, const double* gradient,
                     const double* lower, const double* upper, double* step,
                     int* converged, int* iterations, int* factorization_failed,
                     char* error, size_t error_capacity) {
  if (converged) *converged = 0;
  if (iterations) *iterations = 0;
  if (factorization_failed) *factorization_failed = 0;
  return boundary([&] {
    require(n > 0 && n <= 1024 && hessian && gradient && lower && upper && step &&
            converged && iterations && factorization_failed, "invalid native QP arguments");
    BoxQP quadratic(n);
    const QPResult result = quadratic.solve(hessian, gradient, lower, upper, step);
    *converged = result.converged;
    *iterations = result.iterations;
    *factorization_failed = result.factorization_failed;
  }, error, error_capacity);
}

int x2_native_preview_fit(int frames, int joints, const double* reference,
                          const double* lower, const double* upper,
                          const double* factor, double rho, double* out_position,
                          int* iterations, double* residual,
                          char* error, size_t error_capacity) {
  if (iterations) *iterations = 0;
  if (residual) *residual = 0.;
  return boundary([&] {
    require(reference && lower && upper && factor && out_position && iterations && residual,
            "invalid native preview arguments");
    preview_fit(frames, joints, reference, lower, upper, factor, rho,
                out_position, *iterations, *residual);
  }, error, error_capacity);
}

int x2_native_reference_project(int frames, int joints, const double* fitted,
                                double dt, const double* lower, const double* upper,
                                const double* velocity_limit, const double* acceleration,
                                const double* incoming_velocity, double* out_position,
                                char* error, size_t error_capacity) {
  return boundary([&] {
    require(fitted && lower && upper && velocity_limit && acceleration && incoming_velocity && out_position,
            "invalid native reference projection arguments");
    reference_project(frames, joints, fitted, dt, lower, upper, velocity_limit, acceleration,
                      incoming_velocity, out_position);
  }, error, error_capacity);
}

}  // extern "C"
