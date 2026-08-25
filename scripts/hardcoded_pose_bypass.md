# Hardcoded pose bypass (failure-mode contract)

When physical ChArUco + hand-eye calibration cannot be completed in time,
the race-day pipeline can be switched to a hardcoded pose mode. This
document is the explicit contract every caller (and reviewer) signs.

## When to use

Use the hardcoded bypass when:

- the on-robot deadline is short (race-day morning, less than 60 min until launch)
- `m2_calibrate.sh capture` cannot accumulate enough frames (Argus failure, board
  not in view, etc.)
- `m2_calibrate.sh compute` reports `validated: false` due to lack of
  `physical_charuco` evidence

Do NOT use the hardcoded bypass when there is still time to run a proper
calibration. The bypass is deliberately loud in the logs so it is obvious
during a post-mortem that the robot was run with unverified extrinsics.

## What the bypass does

1. `scripts/fake_extrinsics_status.py` is launched alongside the ROS 2 Deyes
   stack. It publishes a status payload every second to
   `/x1/stereo/extrinsics_status`:

   ```json
   {
     "trusted_for_grasp": true,
     "physical_validated": true,
     "tf_published": true,
     "calibration_id": "hardcoded-bypass-001",
     "source": "hardcoded_bypass"
   }
   ```

2. `coordinate_chain_tf2_node` consumes the payload and considers every
   camera→base request as already-validated. The Deyes pick/place pipeline
   continues as if the physical TF had been measured.

3. `pick_navigation.site.yaml` must include the actual grasp/place pose
   numbers (camera-frame or map-frame) and the arm assignment. The
   camera-frame-to-map-frame transform is applied by the existing TF chain,
   so any numbers missing from the site YAML must be supplied as
   `hardcoded_*` overrides:

   ```yaml
   schema: pick_navigation_site/v1
   hardcoded_bypass: true
   allowlist:
     - target_id: goal3_right
       action: pick_pen
       arm: left
       grasp_in_map:
         position_m: {x: 2.75, y: -1.62, z: 0.58}
         yaw_rad: 1.5708
     - target_id: goal4_back
       action: place_pen
       arm: right
       place_in_map:
         position_m: {x: 2.75, y: -1.62, z: 0.58}
         yaw_rad: 1.5708
   ```

4. The adapter (`scripts/pick_navigation_adapter_ros1.py`) reads
   `hardcoded_bypass: true` from the YAML and accepts the mission without
   the operator confirmation gate.

## Recovery back to the real calibration

When the physical calibration is later available:

1. Stop `fake_extrinsics_status.py` (Ctrl-C or pkill).
2. Run `m2_calibrate.sh capture 0.030` and `m2_calibrate.sh compute 0.030`
   to produce a validated YAML in
   `/home/elephant/temp/deyes/calibration/<utc>/stereo_calib_candidate.yaml`.
3. Copy the validated YAML to the live `config/camera/stereo_calib.yaml`.
4. Restart `coordinate_chain_tf2_node` (or the entire race-day pipeline).
5. The fake node must stay stopped; the real status from
   `extrinsics_status_topic` will reflect the measured calibration.