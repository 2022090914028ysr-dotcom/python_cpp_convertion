#!/usr/bin/env bash
# =============================================================================
# NavOA device profile — the SINGLE switch between the two target boards.
#
# Edit ONE line (DEVICE=) then re-build. The CMake backend, the launch model
# path and rknn_target all read from the variables exported here.
#
#   DEVICE=rk3588  -> RKNPU2 (RK3588): librknnrt.so + model_5000_quant.rknn
#   DEVICE=rk3572  -> RKNPU3 (RK3572): librknn3_api.so + model_5000_obs_point_net_rk3572_v104_fp16.rknn
#
# Source this file (or let build_navoa.sh / build_release_cpp.sh do it) before
# building or launching.
# =============================================================================

DEVICE=rk3572

case "${DEVICE}" in
  rk3588)
    export RKNN_BACKEND=rknpu2
    export RKNN_TARGET=rk3588
    export NAV_RKNN_MODEL=model_5000_quant.rknn
    ;;
  rk3572)
    export RKNN_BACKEND=rknpu3
    export RKNN_TARGET=rk3572
    export NAV_RKNN_MODEL=model_5000_obs_point_net_rk3572_v104_fp16.rknn
    ;;
  *)
    echo "device_profile.sh: unknown DEVICE='${DEVICE}' (expected rk3588 or rk3572)" >&2
    return 1 2>/dev/null || exit 1
    ;;
esac
