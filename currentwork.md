The mission agent is finished, so all three agents have reported. Steps 1 to 3 of 5 are complete, step 4 is at phase B, and step 5 (the rebuild) waits on your answers below.

## Mission and VTOL result

The new mission path alone fixes the back transition. The agent changed no `.parm` line.

| Run (export folder) | Max pitch | Balloon | Overshoot |
|---|---|---|---|
| Last flight, old path (155728) | 25.1° | 9 m | 133 m |
| Short mission, old path (221347) | 20.0° | 7.1 m | 0 m |
| Short mission, new path (222541) | 16.7° | 4.0 m | 0 m |
| Full study, new path (224911) | 15.1° | 5.3 m | 0 m |

- **Cause:** the twin sinks only 1.0 to 1.2 m/s at idle, so the old descent leg was much too short. The new path adds a descent leg and a 10 s level leg. The transition then starts 133 m before the hover point, which is 1.5 times the stopping distance.
- **New mission `rosella_short`:** about 3.5 min long, for quick SITL tests.
- **Parameters tested and not applied:**
  - `Q_P_ANGLE_MAX` 15 had no effect.
  - `Q_TRANSITION_MS` 5000: the agent left it alone because the current value comes from the sizing.
  - `Q_BCK_PIT_LIM` was not flown: in 4.7.0 it acts only with `Q_FWD_THR_USE` 1 or 2.
- **The elevator oscillation did not come back** in any new run. The agent also could not reproduce it with the old path.
- **No package build yet.** The mission change reaches the package only after the AeroSandbox sizing job runs again. My ESC edit changed the model file, so step 5 needs that run anyway.

## Decisions for you

1. **Pitch gain:** lowering `PTCH_RATE_FF` from 1.41 to 0.7 calms the elevator by 35 %, but adds 2° to 3° of pitch. The oscillation did not occur in the new runs, so the benefit is unproven. I recommend no change now.
2. **`Q_M_THST_EXPO`:** a fit to the Rosella throttle map gives 0.82 to 0.86. The current 0.65 is the SITL default. SITL showed no change with 0.82, but I recommend it because it comes from data.
3. **Too little drag:** the low idle sink points to a drag model that is too low. VSPAERO agrees: its wing and body CD0 is 0.0194, against 0.0132 in AeroSandbox. I recommend that the fusion (phase C) take CD0 from VSPAERO. I would then measure the idle sink again before the mission geometry is final.
4. **Path length test:** the 1.2 km descent makes the study path 8.5 % longer than the sizing path, and the test allows 5 %. Should I add the descent leg to the sizing mission (which changes the sizing energy), or raise the test limit?
5. **Mission tests:** two tests expect two missions, but there are now three. I plan to update them to three unless you object.

After your answers, step 5 takes about 1 hour: the sizing run, two builds, two packs, the Aerolink build and check, and one short SITL flight.