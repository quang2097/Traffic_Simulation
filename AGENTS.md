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
