# Project direction

Native is the only engine targeted for ongoing development and optimization,
as requested by the user on 2026-12-10.

- Live training, simulator validation and policy evaluation must use Native.
  Do not introduce a SUMO runtime, TraCI connection or SUMO fallback into these workflows.
- Existing SUMO integration is legacy. Do not develop or optimize it unless the
  user explicitly changes this direction. Retaining legacy source does not make
  SUMO an active development target.
- Run Native checks for current training changes. The legacy-named
  `sumo_ui_smoke` executable also provides Native modes, including
  `policy-notebook-native`; its filename does not require running SUMO.
- Preserve the complete Tg, yellow and Tr safety pipeline and existing model/data
  compatibility while improving Native behavior.

See `README.md`, `training script/README.md` and `docs/AI_SYSTEM_HANDOFF.md`
for the implemented architecture, training controls and validation workflow.

# Training regression guardrails

- Dataset imports must validate the entire batch before committing replay rows,
  priorities, ring position or used seeds. A rejected import must be safe to retry.
- Validate finite episode clocks, a time-zero start, elapsed duration, legal
  integer actions and both decision kinds before reconstructing learning returns.
  Validate reward traces even for startup/mandatory steps omitted from replay.
- Reject negative indices and boolean actions before sending Native `STEP`.
  Match exported camera/group bindings to the network's actual membership buffer;
  matching observation widths alone do not establish compatibility.
- Resolve the runner through `scripts/native_runner.py` in both training APIs.
  Multi-config CMake builds use `build/Release`; never silently launch a stale
  root-level executable left by another generator. Fingerprint the selected binary.
- Preserve the actual recorded reward scales in loaders and exports; do not
  hard-code Python copies of C++ reward constants. Live replay must match the
  complete reward profile, not only its version name. Keep embedded notebook
  helpers in sync; the Native suite checks the active notebooks for drift.
- Camera `queue_age_s` is time since the last class change, including None.
  Reset it on every class change, including short/moderate/long changes; it is
  not the duration of a nonempty queue. Run the Native `camera_timing` check.
- For changes to Native training/import/export, run
  `ctest --test-dir build -C Release --output-on-failure -j 1 -L native-training`
  after configuring with `TRAFFIC_RL_PYTHON` and building the safety test targets.
  Confirm `native_training_20261210` is listed; CMake skips Python tests when the
  configured interpreter does not exist. It must remain registered in headless
  builds. The suite uses bounded fixtures, never the notebook's full job.
