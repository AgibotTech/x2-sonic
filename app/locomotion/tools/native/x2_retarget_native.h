#ifndef X2_RETARGET_NATIVE_H
#define X2_RETARGET_NATIVE_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ABI v3: double arrays are contiguous float64, row major; index arrays int32.
 * Input pointers remain caller-owned for one synchronous call. Output buffers
 * are caller-owned. A handle owns an independent MuJoCo model/data and must not
 * be called concurrently. No C++ exception crosses this interface.
 */
enum { X2_NATIVE_ABI_VERSION = 3 };
enum X2NativeStatus {
  X2_NATIVE_OK = 0,
  X2_NATIVE_INVALID_INPUT = 1,
  X2_NATIVE_NUMERICAL_ERROR = 2,
  X2_NATIVE_INTERNAL_ERROR = 3
};
enum X2NativeTermination {
  X2_NATIVE_EVALUATION_BUDGET = 0,
  X2_NATIVE_PROJECTED_GRADIENT = 1,
  X2_NATIVE_STALLED_STEP = 2,
  X2_NATIVE_RELATIVE_COST = 3,
  X2_NATIVE_NEEDS_TRF = 4
};
enum X2NativeFallback {
  X2_NATIVE_NO_FALLBACK = 0,
  X2_NATIVE_QUADRATIC_FACTORIZATION = 1,
  X2_NATIVE_QUADRATIC_NOT_CONVERGED = 2,
  X2_NATIVE_NONPOSITIVE_PREDICTED_DECREASE = 3
};

typedef struct X2NativeFrame {
  int nactive;                    /* nvar = nactive + 3 */
  int nregularizers;              /* 1 or 3; nres = 38 + nactive*nregularizers */
  int nleft_samples;
  int nright_samples;
  const int* active_qpos;         /* nactive model qpos indices */
  const int* variable_dofs;       /* nvar, root translation first */
  const int* feet;                /* 2 body IDs */
  int torso;                     /* torso body ID */
  const int* landmarks;           /* 6 body IDs: knees, elbows, wrists */
  const double* base;             /* model.nq: fixed joints + root quaternion */
  const double* desired_root;     /* 3 */
  const double* target_feet;      /* 2 x 3 */
  const double* target_foot_rot;  /* 2 x 3 x 3, NOT transposed */
  const double* target_torso_rot; /* 3 x 3, NOT transposed */
  const double* target_landmarks; /* 6 x 3 */
  const double* foot_weights;     /* 2 */
  const double* orientation_weights; /* 2 */
  const double* root_weights;     /* 3 */
  const double* landmark_weights; /* 6 */
  const double* regularization_targets; /* nregularizers x nactive */
  const double* regularization_weights; /* nregularizers */
  const double* soles;            /* 2 x 3, foot-local positions */
  const double* left_samples;     /* nleft_samples x 3, local primitive centers */
  const double* left_radii;       /* nleft_samples */
  const double* right_samples;    /* nright_samples x 3 */
  const double* right_radii;      /* nright_samples */
  double clearance;
} X2NativeFrame;

typedef struct X2NativeOptions {
  int max_nfev;
  double ftol;
  double xtol;
  double gtol;
} X2NativeOptions;

typedef struct X2NativeSolveResult {
  double cost;
  int success;
  int nfev;
  int njev;
  int qp_iterations;
  int rejected_trials;
  int termination;               /* X2NativeTermination */
  int fallback_reason;           /* X2NativeFallback */
} X2NativeSolveResult;

int x2_native_abi_version(void);
size_t x2_native_frame_size(void);
size_t x2_native_options_size(void);
size_t x2_native_result_size(void);
int x2_native_mujoco_header_version(void);
int x2_native_mujoco_runtime_version(void);
int x2_native_create(const char* xml_path, void** handle, int* nq, int* nv,
                     char* error, size_t error_capacity);
void x2_native_destroy(void* handle);

/* jacobian may be NULL. If present, evaluates residual and Jacobian at x.
 * residual must have nres entries; Jacobian must have nres*nvar entries.
 */
int x2_native_evaluate(void* handle, const X2NativeFrame* frame, const double* x,
                       double* residual, double* jacobian,
                       char* error, size_t error_capacity);

/* Native solve never calls Python/TRF. NEEDS_TRF returns the last accepted x,
 * its cost and counters; Python may continue TRF using max_nfev - nfev.
 * All arrays initial/lower/upper/out_x contain nvar entries.
 */
int x2_native_solve(void* handle, const X2NativeFrame* frame,
                    const double* initial, const double* lower, const double* upper,
                    const X2NativeOptions* options, double* out_x,
                    X2NativeSolveResult* result, char* error, size_t error_capacity);

/* Independent active-set QP entry for numerical verification. A positive
 * factorization_failed is a recoverable request for TRF, not convergence.
 */
int x2_native_box_qp(int n, const double* hessian, const double* gradient,
                     const double* lower, const double* upper, double* step,
                     int* converged, int* iterations, int* factorization_failed,
                     char* error, size_t error_capacity);

/* Joint-reference ADMM fit, independent of the MuJoCo model. reference and
 * out_position are frames*joints; lower/upper are (3*frames)*joints and
 * constrain [position; backward difference; second backward difference].
 * factor is 3*frames, using scipy.linalg.cholesky_banded(lower=True) layout:
 * factor[k*frames+i] = L[i+k,i]. The caller supplies the cached factor of
 * I + rho*A.T*A. Exactly the Python preview's 500-iteration budget, 1e-6
 * primal/change tolerances, initialization and all-joint stopping are used.
 * Callers retain the feasible-reference fast path. The final projection may
 * use x2_native_reference_project below with identical causal semantics.
 */
int x2_native_preview_fit(int frames, int joints, const double* reference,
                          const double* lower, const double* upper,
                          const double* factor, double rho, double* out_position,
                          int* iterations, double* residual,
                          char* error, size_t error_capacity);

/* Final causal feasible projection, independent of MuJoCo. fitted/out_position
 * are frames*joints; all bounds and incoming_velocity are joints. The first
 * position is preserved; later velocities use the exact discrete braking
 * bound and damped position feedback from JointLimitPostprocessor._project.
 * No preview state is retained and no fitting iteration/limit is changed.
 */
int x2_native_reference_project(int frames, int joints, const double* fitted,
                                double dt, const double* lower, const double* upper,
                                const double* velocity_limit, const double* acceleration,
                                const double* incoming_velocity, double* out_position,
                                char* error, size_t error_capacity);

#ifdef __cplusplus
}
#endif
#endif
