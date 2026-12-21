#!/usr/bin/env bash
# PC2-resident deploy launcher invoked by the SONIC stack entry point.
#
# WHY THIS FILE EXISTS (2026-07-29 blocked-ignition incident):
# the ritual scripts used to launch the deploy via log/start_x2_deploy.sh,
# which x2_pc2_daemons.sh REGENERATES from the laptop on every `start` with
# whatever flags that session used. A tethered session that omitted
# --no-confirm left a body behind whose deploy sat forever at the
# "Stop MC and launch policy? [y/N]" gate inside a detached tmux pane --
# unanswerable from a gamepad. The robot's ignition path must never depend
# on what the last laptop command happened to be.
#
# SAFETY: --no-confirm is baked in HERE, and only here, because on this
# path the operator confirmation is the ritual chord (L1+L2+R1+R2+Y,
# deliberately hard to press by accident) plus the pose-stream gate the
# ritual scripts run before this file is allowed to execute. Laptop-driven
# starts via x2_pc2_daemons.sh keep their interactive y/N gate.
#
# Arg set mirrors the 2026-07-28 hardware-verified deploy body, minus
# --vla-resume-host (that's the laptop/Quest3 SAFE_IDLE resume PUB; empty
# disables the socket, and the deploy still self-exits SAFE_IDLE on the
# first non-stale pose frame -- no laptop involved).
#
# Overridables (env), defaults = current deployed state:
#   X2_RITUAL_MODEL        sonic ONNX   (REQUIRED; the launcher environment sets it -- the shipped
#                                        template points at policies/x2_sonic_v16ft8_45000_dual.onnx)
#   X2_RITUAL_TUNING       tuning YAML  (default trained_gains_s0_inc_waistmc.yaml; the launcher environment sets it)
#   X2_RITUAL_HEAD_BYPASS  {ref,off}    (default ref -- pad head-look; SONIC's
#                                        own head tracking saturates ~+-10 deg)
#   X2_RITUAL_HEAD_DEV     rad          head dev clamp. Defaults: 0.40 when
#                                        bypass=ref (~= full joint range,
#                                        yaw +-0.366 / pitch +-0.384), 0.01
#                                        when off (legacy head-straight pin)
#
# TUNING DEFAULT = trained_gains_s0_inc_waistmc.yaml (the shipped preset:
# unity kp/kd scales for vendor-plant models plus MC-stiffness waist pitch);
# the launcher environment normally pins X2_RITUAL_TUNING explicitly. The
# 2026-07-29 waist-wobble incident (battery pull) ran the launcher's
# original default, walking_recovery_loose.yaml -- inherited blindly from
# the previous night's laptop session body. recovery_loose is soft_kp's
# ANCESTOR: waist_pr kp 2.81 (vs 2.00) and untrimmed kd, i.e. the exact
# action-jump-times-kp slam mode soft_kp's header documents. The ritual
# default must be the ritual-proven config, never whatever a laptop
# experiment last used.

# X2_RITUAL_INTRA_OP {1,2,3,...}  (default 3)
# ONNX Runtime threads INSIDE one inference call.
#
# 1 (the binary's own default) IS NOT ENOUGH FOR v13. Set to 1 on 2026-08-25
# for era-consistency in the armature matrix; the very next run failed. The
# 50 Hz control loop ran 22-36 ms against its 20 ms budget, and because every
# callback shared one MutuallyExclusive group, that saturated the executor:
# the 500 Hz writer fell to 3.4 Hz and the state subscriptions starved until
# all five sources read stale -> SAFE_HOLD. Meanwhile the policy integrated
# open-loop on frozen observations and drove the waist command to 129/162 deg
# (clamped at 0.45 rad, so the robot never moved).
#
# 2 was added 2026-08-24 because v13 (166 MB, ~2.85x the v0-era 58 MB models)
# was visibly slower -- correct reasoning. Even at 2 the >25 ms tail was
# 0.6% -> 3.7%, i.e. already near the edge. 3 buys headroom on 8 cores while
# leaving room for the executor and the 500 Hz writer.
#
# Ignition is the pad chord, so there is no shell to export from -- change the
# number on the --intra-op-threads line below to A/B it, and compare tick.csv
# period tails on the SAME model.
set -eo pipefail
[[ ${SONIC_PC2_LAUNCH:-} == 1 ]] || { printf '%s\n' 'Use ./bin/sonic stack.' >&2; exit 2; }
APP_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
PREFIX="${PC2_PREFIX:-$APP_DIR}"
TRACKER_PROVIDER="${X2_TRACKER_ONNX_PROVIDER:-cpu}"
TRACKER_CUDA_MODE="${X2_TRACKER_CUDA_MODE:-standard}"
TRACKER_ORT_ROOT="${X2_TRACKER_ORT_ROOT:-${APP_DIR}/../.deps/onnxruntime}"
case "${TRACKER_PROVIDER}" in
    cpu|cuda) ;;
    *) echo "[ritual-launch] FATAL: X2_TRACKER_ONNX_PROVIDER must be cpu or cuda" >&2; exit 1 ;;
esac
if [ ! -f "${TRACKER_ORT_ROOT}/lib/libonnxruntime.so" ]; then
    echo "[ritual-launch] FATAL: Tracker ONNX Runtime missing: ${TRACKER_ORT_ROOT}/lib/libonnxruntime.so" >&2
    exit 1
fi
case "${TRACKER_CUDA_MODE}" in
    standard|graph|graph-high) ;;
    *) echo "ERROR: invalid X2_TRACKER_CUDA_MODE" >&2; exit 1 ;;
esac
if [[ "${TRACKER_PROVIDER}" != cuda && "${TRACKER_CUDA_MODE}" != standard ]]; then
    echo "ERROR: CUDA graph requires cuda provider" >&2; exit 1
fi
echo "[ritual-launch] Tracker backend=${TRACKER_PROVIDER}, CUDA mode=${TRACKER_CUDA_MODE}, ORT=${TRACKER_ORT_ROOT}"
MODEL="${X2_RITUAL_MODEL:?the launcher environment must set X2_RITUAL_MODEL}"
echo "[ritual-launch] resolved: X2_RITUAL_MODEL=${MODEL}"
echo "[ritual-launch] resolved: X2_WB_TOKEN_MODEL=${X2_WB_TOKEN_MODEL:-<unset>}  X2_WB_TOKENIZER=${X2_WB_TOKENIZER:-<unset>}  X2_PLANT=${X2_PLANT:-<unset>}"
TUNING="${X2_RITUAL_TUNING:-${PREFIX}/gear_sonic_deploy/configs/real_deploy_tuning/trained_gains_s0_inc_waistmc.yaml}"
if [ ! -f "${TUNING}" ]; then
    echo "[ritual-launch] FATAL: tuning preset ${TUNING} not found on PC2." >&2
    echo "                 Set X2_RITUAL_TUNING in the launcher environment to a" >&2
    echo "                 preset staged under ${PREFIX}/gear_sonic_deploy/configs/real_deploy_tuning/." >&2
    exit 1
fi
# Head bypass: force-write head targets from the ZMQ reference (pad
# head-look overlay in the kplanner daemon). The old hard pin
# (--max-target-dev-head 0.01) defeats it, so the dev clamp opens to
# ~full joint range whenever the bypass is on. Kill switch:
# X2_RITUAL_HEAD_BYPASS=off restores the exact legacy behaviour.
HEAD_BYPASS="${X2_RITUAL_HEAD_BYPASS:-ref}"
if [ "${HEAD_BYPASS}" = "ref" ]; then
    HEAD_DEV="${X2_RITUAL_HEAD_DEV:-0.40}"
else
    HEAD_DEV="${X2_RITUAL_HEAD_DEV:-0.01}"
fi
# --- whole-body teleop toggle (2026-08-29) -----------------------------------
# Env-driven like every other session knob (pad-chord ignition, no keyboard):
# X2_WHOLE_BODY_TELEOP=1 in the launcher environment repoints the pose/token source at
# the LAPTOP's pico_token_sender.py and adds --whole-body-teleop. The binary
# refuses a non-token model in this mode (and a token model outside it), so a
# half-flipped env fails loudly at start, before the robot moves. The
# pose-ref starvation watchdog is FORCED ON here -- stream loss -> SAFE_IDLE
# is the whole-body safety story; the pad session keeps its legacy disable.
# HYBRID (2026-08-29): pad/kplanner stays PRIMARY in every mode — same
# localhost pose chain, same watchdog posture as every demo to date. The
# whole-body flag only ARMS the overlay: token graph loaded alongside,
# deploy connects to the laptop sender, and the token drives ONLY while
# its stream is fresh AND the operator is engaged (grips). Stream loss or
# disengage = pad has authority again, no SAFE_IDLE theatrics.
VLA_HOST=localhost
VLA_PORT=5558
WATCHDOG_ARGS=(--deploy-extra-arg --disable-pose-ref-watchdog)
# IGNITION GATE (2026-08-30 battery-pull incident): the deploy must never
# ignite while the kplanner is dead. The kplanner's pose PUB binds :5556;
# no listener there = kplanner crashed or still loading = pad chain AND the
# pad e-stop chord are dead. The old pose-frame gate passed on the
# watchdog's idle fallback, hiding exactly this. Wait for the bind (ONNX
# load takes ~5 s), then refuse loudly.
KP_OK=""
for _ in $(seq 1 30); do
    if ss -tln 2>/dev/null | grep -q ':5556 '; then KP_OK=1; break; fi
    sleep 1
done
if [ -z "${KP_OK}" ]; then
    echo "[ritual-launch] FATAL: kplanner pose PUB (:5556) never bound — kplanner dead or crashed. REFUSING IGNITION (pad + pad-e-stop would be dead). Check log/pc2_kplanner.log"
    exit 1
fi

WB="${X2_WHOLE_BODY_TELEOP:-0}"
DUAL_MODEL=""
case "${MODEL}" in
    *_dual.onnx)
        # Native dual-head uses this one ONNX graph for both required CLI
        # arguments. The deployer's legacy --model slot is unused for inference.
        DUAL_MODEL="${MODEL}"
        MODEL="${DUAL_MODEL}"
        [ -f "${DUAL_MODEL}" ] || { echo "[ritual-launch] FATAL: dual graph not found: ${DUAL_MODEL}"; exit 1; }
        WB=1
        # Validate the actual graph metadata before starting the controller.
        DUAL_CHECK=$("${SONIC_PC2_VENV:?}/bin/python" - "$DUAL_MODEL" <<'PYEOF'
import sys
try:
    import onnxruntime as ort
    so = ort.SessionOptions(); so.log_severity_level = 3
    meta = dict(ort.InferenceSession(sys.argv[1], so, providers=["CPUExecutionProvider"]).get_modelmeta().custom_metadata_map)
except Exception as exc:  # noqa: BLE001
    print(f"CHECK-ERROR {exc!r}"); sys.exit(0)
if meta.get("graph_kind") != "native_dual_head":
    print(f"MISMATCH graph_kind={meta.get('graph_kind')}")
elif not meta.get("codec_fingerprint") or not meta.get("source_checkpoint"):
    print("UNSTAMPED")
else:
    print(f"OK {meta.get('source_checkpoint','?')} {meta['codec_fingerprint'][:20]}")
PYEOF
)
        case "$DUAL_CHECK" in
            MISMATCH*) echo "[ritual-launch] FATAL: invalid dual graph metadata $DUAL_CHECK — REFUSING"; exit 1 ;;
            UNSTAMPED*) echo "[ritual-launch] FATAL: dual graph metadata unstamped — re-export with export_native_all.sh"; exit 1 ;;
            OK*) echo "[ritual-launch] dual graph metadata: $DUAL_CHECK" ;;
            *) echo "[ritual-launch] FATAL: dual graph metadata check could not run: $DUAL_CHECK"; exit 1 ;;
        esac
        ;;
esac
if [ -n "${DUAL_MODEL}" ]; then
    WB_ARGS=(--deploy-extra-arg --whole-body-teleop --deploy-extra-arg --dual-model --deploy-extra-arg "$DUAL_MODEL" --deploy-extra-arg --smpl-intent-port --deploy-extra-arg 5573 --deploy-extra-arg --wb-switch-ramp-s --deploy-extra-arg "${X2_WB_SWITCH_RAMP_S:-0.4}")
    if [[ -n ${X2_WB_OPERATOR_ROOT_LEVEL:-} ]]; then
        WB_ARGS+=(--deploy-extra-arg --operator-root-level --deploy-extra-arg "$X2_WB_OPERATOR_ROOT_LEVEL")
    fi
    pkill -f "pc2_pico_token_servic[e]" 2>/dev/null || true
    echo "[ritual-launch] WHOLE-BODY DUAL-HEAD armed: ${DUAL_MODEL} (deploy binds the SMPL intent stream on :5573; no token service); pad remains primary"
elif [ "${WB}" = "1" ]; then
    # QUEST-SPLIT (2026-08-29): the token service runs HERE on PC2 —
    # local debug echo, local token publish; the laptop streams only
    # intent to the service's :5573. Nothing state-critical on wifi.
    # No silent defaults: the token graph + SMPL tokenizer are bring-your-own
    # (MODELS.md); the launcher environment sets
    # both next to X2_RITUAL_MODEL.
    WB_TOKEN="${X2_WB_TOKEN_MODEL:?the launcher environment must set X2_WB_TOKEN_MODEL}"
    WB_TOKENIZER="${X2_WB_TOKENIZER:?the launcher environment must set X2_WB_TOKENIZER}"
    [ -f "${WB_TOKEN}" ] || { echo "[ritual-launch] FATAL: X2_WB_TOKEN_MODEL not found: ${WB_TOKEN}"; exit 1; }
    [ -f "${WB_TOKENIZER}" ] || { echo "[ritual-launch] FATAL: X2_WB_TOKENIZER not found: ${WB_TOKENIZER}"; exit 1; }
    # CODEC-FINGERPRINT PREFLIGHT (2026-09-01). The tokenizer and the actor
    # must share one codec generation (phi-tables sha stamped as
    # 'codec_fingerprint' in ONNX metadata). A silent default put the
    # armA-era v11release tokenizer in front of the S1-10k actor and the
    # robot ignored the operator's pose on engage — no check in the chain
    # could see it. REFUSE when both stamps exist and differ; WARN (only)
    # when either artifact predates stamping. X2_ALLOW_CODEC_MISMATCH=1
    # overrides for deliberate cross-era experiments.
    # Read the stamps through onnxruntime session metadata (present in the
    # PC2 venv), NOT the onnx package (absent there) -- same as the
    # dual-head pairing check above. A check that cannot run is FATAL.
    if [ "${X2_ALLOW_CODEC_MISMATCH:-0}" != "1" ]; then
        FPR_CHECK=$("${SONIC_PC2_VENV:?}/bin/python" - "$MODEL" "$WB_TOKENIZER" <<'PYEOF'
import sys
try:
    import onnxruntime as ort
    def fpr(p):
        so = ort.SessionOptions(); so.log_severity_level = 3
        meta = ort.InferenceSession(p, so, providers=["CPUExecutionProvider"]).get_modelmeta()
        return dict(meta.custom_metadata_map).get("codec_fingerprint", "")
    a, t = fpr(sys.argv[1]), fpr(sys.argv[2])
except Exception as exc:  # noqa: BLE001
    print(f"CHECK-ERROR {exc!r}"); sys.exit(0)
if a and t and a != t:
    print(f"MISMATCH actor={a[:12]} tokenizer={t[:12]}")
elif not a or not t:
    print("UNSTAMPED")
else:
    print(f"OK {a[:12]}")
PYEOF
)
        case "$FPR_CHECK" in
            MISMATCH*)
                echo "FATAL: codec fingerprint $FPR_CHECK" >&2
                echo "       tokenizer and actor are DIFFERENT codec generations;" >&2
                echo "       the robot would not track the operator. Fix" >&2
                echo "       X2_WB_TOKENIZER / X2_RITUAL_MODEL to an era-matched" >&2
                echo "       pair, or set X2_ALLOW_CODEC_MISMATCH=1 deliberately." >&2
                exit 1 ;;
            UNSTAMPED*)
                echo "WARNING: codec fingerprint unstamped on actor and/or tokenizer" >&2
                echo "         (pre-2026-09-01 export) — era match NOT verified." >&2 ;;
            OK*)
                echo "codec fingerprint preflight: $FPR_CHECK" ;;
            *)
                echo "FATAL: codec fingerprint preflight could not run: $FPR_CHECK" >&2
                echo "       (onnxruntime missing in ${SONIC_PC2_VENV}, or unreadable ONNX);" >&2
                echo "       set X2_ALLOW_CODEC_MISMATCH=1 only for a deliberate cross-era run." >&2
                exit 1 ;;
        esac
    fi
    WB_ARGS=(--deploy-extra-arg --whole-body-teleop --deploy-extra-arg --token-model --deploy-extra-arg "$WB_TOKEN" --deploy-extra-arg --token-zmq-host --deploy-extra-arg localhost --deploy-extra-arg --token-zmq-port --deploy-extra-arg 5574)
    # Sweep any stale service AND wait for :5574/:5573 to free — spawning
    # right after pkill races the dying process's port release: the fresh
    # service crashes on EADDRINUSE while the zombie keeps serving OLD code
    # into the same log (sim rehearsal falls #3/#4, 2026-08-29).
    pkill -f "pc2_pico_token_servic[e]" 2>/dev/null || true
    for _ in $(seq 1 25); do
        ss -tln 2>/dev/null | grep -qE ':5574 |:5573 ' || break
        sleep 0.2
    done
    if ss -tln 2>/dev/null | grep -qE ':5574 |:5573 '; then
        echo "[ritual-launch] FATAL: ports 5574/5573 still bound after stale token-service sweep — refusing whole-body launch"
        exit 1
    fi
    nohup "${SONIC_PC2_VENV:?}/bin/python" "${PREFIX}/gear_sonic/scripts/pc2_pico_token_service.py" \
        --tokenizer "${WB_TOKENIZER}" --debug-port 5557 \
        --planner-cmd-port 5563 \
        ${X2_WB_OPERATOR_ROOT_LEVEL:+--operator-root-level "${X2_WB_OPERATOR_ROOT_LEVEL}"} \
        > "${PREFIX}/log/pico_token_service.log" 2>&1 &
    WB_SVC_PID=$!
    sleep 1.5
    if ! kill -0 "${WB_SVC_PID}" 2>/dev/null; then
        echo "[ritual-launch] FATAL: token service died at startup — log follows:"
        sed 's/^/    | /' "${PREFIX}/log/pico_token_service.log"
        exit 1
    fi
    echo "[ritual-launch] WHOLE-BODY OVERLAY armed: token service pid ${WB_SVC_PID} (intent :5573, tokens localhost:5574); pad remains primary"
else
    WB_ARGS=()
fi

LOG_DIR="${PREFIX}/log/deploy_ritual_$(date +%Y%m%d_%H%M%S)"

echo "[ritual-launch] pid=$$ model=${MODEL}"
echo "[ritual-launch] tuning=${TUNING}"
echo "[ritual-launch] head_bypass=${HEAD_BYPASS} head_dev=${HEAD_DEV}"
echo "[ritual-launch] log_dir=${LOG_DIR}"
echo "[ritual-launch] starting at $(date -u +%Y-%m-%dT%H:%M:%SZ)"
echo "[ritual-launch] ---- deploy body (first installation: interactive MC handoff required) ----"

cd "${PREFIX}/gear_sonic_deploy" || exit 1
# For the standard stack, let the supervisor wait on the shell that owns
# the MC handoff traps, not on an intermediate shell.
DEPLOY_LAUNCH=("${PREFIX}/gear_sonic_deploy/deploy_x2.sh")
if [[ -z "${WB_SVC_PID:-}" ]]; then
    DEPLOY_LAUNCH=(exec "${DEPLOY_LAUNCH[@]}")
fi
"${DEPLOY_LAUNCH[@]}" onbot --no-docker --vla \
        --vla-zmq-host "${VLA_HOST}" --vla-zmq-port "${VLA_PORT}" --vla-zmq-topic pose \
        --vla-debug-port 5557 --vla-debug-topic x2_debug \
        --wrist-bypass ik \
        --head-bypass "${HEAD_BYPASS}" \
        --model "${MODEL}" \
        --intra-op-threads "${X2_RITUAL_INTRA_OP:-3}" \
        --deploy-extra-arg --onnx-provider \
        --deploy-extra-arg "${TRACKER_PROVIDER}" \
        --deploy-extra-arg --onnx-cuda-mode \
        --deploy-extra-arg "${TRACKER_CUDA_MODE}" \
        --log-dir "${LOG_DIR}" \
        --deploy-extra-arg --timing-seconds \
        --deploy-extra-arg "${X2_TIMING_SECONDS:-0}" \
        --deploy-extra-arg --flight-recorder-seconds \
        --deploy-extra-arg "${X2_FLIGHT_SECONDS:-30}" \
        --onbot-ws "${SONIC_PC2_WS:?}" \
        --onbot-venv "${SONIC_PC2_VENV:?}" \
        --onbot-onnxruntime "${TRACKER_ORT_ROOT}" \
        --onbot-aimdk-prefix "${PC2_AIMDK_PREFIX:?}" \
        "${WATCHDOG_ARGS[@]}" "${WB_ARGS[@]}" \
        --tuning-config "${TUNING}" \
        --max-target-dev-head "${HEAD_DEV}"
