"""Pure reporting helpers for read-only retarget timing diagnostics."""
from collections import Counter
from copy import deepcopy


def solver_details(result):
    """Detach the solver's existing counters without retaining trajectory arrays."""
    if not isinstance(result, (tuple, list)) or len(result) != 2 or not isinstance(result[1], dict):
        return None
    report = result[1]
    rows = report.get('solver_frame_results')
    if not isinstance(rows, list) or not all(isinstance(row, dict) for row in rows):
        return None
    rows = deepcopy(rows)

    def total(key):
        values = [row.get(key) for row in rows]
        # An absent counter (for example QP iterations with TRF) is not zero.
        return sum(values) if values and all(isinstance(value, int) for value in values) else None

    return {
        'solver': report.get('ik_solver'),
        'frames': len(rows),
        'converged_frames': sum(row.get('success') is True for row in rows),
        'function_evaluations': total('nfev'),
        'jacobian_evaluations': total('njev'),
        'qp_iterations': total('qp_iterations'),
        'rejected_trials': total('rejected_trials'),
        'trf_fallback_frames': sum(bool(row.get('fallback_reason')) for row in rows),
        'termination_counts': dict(Counter(row['termination'] for row in rows if row.get('termination'))),
        'fallback_reason_counts': dict(Counter(row['fallback_reason'] for row in rows if row.get('fallback_reason'))),
        'solver_frame_results': rows,
    }
