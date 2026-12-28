## Notes by the team

**Changes to the pipeline since `pipeline-v1`:** none to its settings or method. The code was made faster, and results on two test walks agree to better than a billionth of a metre.

**Changes to pass marks or truth definition:** none.

**Fewer walks than planned (29 December 2026):** the plan asks for at least 100 walks per configuration. The laptop ran out of memory with 3 processes, and the full set would have taken 17 hours or more with 2. The team reduced the counts to finish in about 8 hours:

| Experiment | Walks per configuration |
| --- | --- |
| E8 | 100, as planned |
| E4, E9 | 50 |
| E3, E5 | 30 |
| E6, E7 | 20 |
| E2 | 30; 10 for cases without randomness |
| E1 | 10, as planned, because it has no randomness |

- This was decided after E8 was known. Of E9, 150 walks had been run, but their results had not been looked at. E9 uses the first 5 walks of each plot for every case, so the extra walks of its first two cases are not counted.
- All configurations still use the same 10 plots, and walk 0, 1, 2... of a plot has the same sensor, calibration and tracking errors in every configuration. Exceptions: in E3, E5 and E7 the route or number of frames changes, so tracking errors and noise are drawn anew; and range noise is drawn anew wherever the sensor sees something else. Differences between configurations are therefore more reliable than the single percentages.
- **E4 and E2 were rebalanced** the same day, before any E4 or E2 result was seen: E4 went from 30 to 50 walks and E2 from 100 to 30. E4 sets the main H2 limits, and the default case is so close to the 90% mark that 30 walks are too few to place them. E2 only ranks the error sources, which needs less precision.
- **Definition of the H2 limit**, fixed at the same time and before any sweep result was seen: the first setting where the share within ±5% drops significantly from the default on the same walks, or where H1 clearly fails. The comparison with the 90% mark is still shown. The H1 pass marks themselves did not change.
- E3 has one extra distance, 2.9 m. It is the default, so it serves as the reference for the other distances.
- With fewer walks the confidence intervals are wider, and limits in the H2 table are less exact.
- E3 and E5 are also reported by tree size and by walk, because E8 showed that small trees and single walks vary most.

**Why the arc target (H3) is missed:** the pipeline leaves out zones that hang over the edge of a trunk, because including them made trunks look too wide in development tests (+5.1 mm mean bias instead of +0.2 mm). Those edge zones are also what would show the last part of the outline, and small trunks lose the most. This was decided before the experiments and was not changed to pass H3.
