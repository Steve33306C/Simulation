## Notes by the team

**Changes to the pipeline since `pipeline-v1`:** none to its settings or method. The code was made faster, and results on two test walks agree to better than a billionth of a metre.

**Changes to pass marks or truth definition:** none.

**Fewer walks than planned (29 December 2026):** the plan asks for at least 100 walks per configuration. The laptop ran out of memory with 3 processes, and the full set would have taken 17 hours or more with 2. The team reduced the counts to finish in 6 to 8 hours:

| Experiment | Walks per configuration |
| --- | --- |
| E8 | 100, as planned |
| E9 | 50 |
| E3, E4, E5 | 30 |
| E6, E7 | 20 |
| E2 | 100, as planned; 10 for cases without randomness |
| E1 | 10, as planned, because it has no randomness |

- This was decided after E8 was known. Of E9, 150 walks had been run, but their results had not been looked at. E9 uses the first 5 walks of each plot for every case, so the extra walks of its first two cases are not counted.
- All configurations still use the same 10 plots, and walk 0, 1, 2... of a plot has the same random numbers everywhere. Differences between configurations are therefore more reliable than the single percentages.
- With fewer walks the confidence intervals are wider, and limits in the H2 table are less exact.
- E3 and E5 are also reported by tree size and by walk, because E8 showed that small trees and single walks vary most.

**Why the arc target (H3) is missed:** the pipeline leaves out zones that hang over the edge of a trunk, because including them made trunks look too wide in development tests (+5.1 mm mean bias instead of +0.2 mm). Those edge zones are also what would show the last part of the outline, and small trunks lose the most. This was decided before the experiments and was not changed to pass H3.
