# 0001 — Takeoff with optical flow only (no GPS)

**Date:** 2026-11-30 · **Status:** accepted (SITL-verified, hardware pending)

## Finding (ArduPilot Copter-4.7.3 SITL, flow + rangefinder, no GPS)
- Arming in GUIDED on the ground fails: `PreArm: Need Position Estimate`. Flow cannot supply a position estimate on the ground (ArduPilot's own OpticalFlowLimits autotest takes off in ALT_HOLD for the same reason).
- On the floor the rangefinder reads ~0 m (below RNGFND1_MIN → "unhealthy") and flow quality is low (SITL: 51). Both are normal on the ground.
- SITL reports flow quality ≈ 51 in flight too, so a fixed threshold of 80 would block all autonomy.
- The EKF ignores SET_GPS_GLOBAL_ORIGIN until it has aligned; the origin must be retried until GPS_GLOBAL_ORIGIN is echoed back.

## Decision
- Takeoff sequence: **ALT_HOLD arm → climb (RC-override throttle) → GUIDED handover at ≥ 0.5 m once flow + rangefinder are healthy → GUIDED climb to 1.0 m.** Implemented in `MavLink.takeoff_assisted`.
- `arm_takeoff` is not flow-gated in the arbiter (it needs origin set, rangefinder data present, and confirmation). All other autonomous actions stay flow-gated.
- `Limits.flow_quality_min` defaults to 50 and must be tuned on the real MTF-01 (BUILD_GUIDE task 8.4).
- `MavLink.ensure_origin()` retries the origin until confirmed.

## Hardware note
On the real drone the pilot's radio also sends RC over ELRS. Until the automatic RC-override climb is validated on hardware, run `Station(..., assisted_takeoff=False)`: the pilot takes off in ALT_HOLD and flips to GUIDED; voice/gesture take over from there.
