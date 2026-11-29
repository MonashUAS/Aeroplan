# Proptimiser blade files

Git ignores the blade files in this folder: they come from the private Proptimiser repository, and AeroPlan is public
(`.gitignore`). The owner decides if they are published.

The design file (`designs/<name>.yaml`) and the state file (`propellers/<name>.state.json`) of each blade that the sizing
models use. `component.proptimiser_home` reads a blade from `work/aerosandbox/<aircraft>/proptimiser/` first. When that
file is missing (a new clone: git ignores `work/`), it reads the copy here.

These are hand copies. Copy a changed blade here by hand, and update the table.

| File | Source | sha256 |
|---|---|---|
| `currawong/designs/Currawong_V1.yaml` | Proptimiser commit fbef09c, `designs/Currawong_V1.yaml` (commit 711ef86 lacks the keys `min_safety_factor`, `loss_in_solve` and `skin_*`, which fbef09c requires) | `e0c7d4353b7b6c5af75f9b254c5c6dcb203cd94f5ec50f8d0cf627fc85ca0339` |
| `currawong/propellers/Currawong_V1.state.json` | Proptimiser commit 711ef86, `propellers/Currawong_V1.state.json` | `6d1c0ba65bd4185bd2ca4467315325c2d52a442099b200cad567bfb7b8eb192c` |
| `redback/designs/MAD_FLUXER_22x6_6_jung.yaml` | Proptimiser commit fbef09c, `designs/MAD_FLUXER_22x6_6_jung.yaml` (Jung 2021 T-motor shape). The aero data are the same as the file of 2026-10-21. The new keys are neutral. `mat_density` changed from 1700 to 376.2 (blade mass only) | `91a5e66fc99c6e59934c1db931f5a4da24d42321a950022b6dd2df6e7306a69e` |
| `redback/propellers/MAD_FLUXER_22x6_6_jung.state.json` | Proptimiser commit fbef09c, `propellers/MAD_FLUXER_22x6_6_jung.state.json` | `00f942535debf2cf53c6057041aa4390c4387d304a6af16ae5d7499aab506137` |
