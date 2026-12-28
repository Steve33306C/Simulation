## Notes by the team

**Changes to the pipeline since `pipeline-v1`:** none to its settings or method. The code was made faster, and results on two test walks agree to better than a billionth of a metre.

**Changes to pass marks or truth definition:** none.

**Why the arc target (H3) is missed:** the pipeline leaves out zones that hang over the edge of a trunk, because including them made trunks look too wide in development tests (+5.1 mm mean bias instead of +0.2 mm). Those edge zones are also what would show the last part of the outline, and small trunks lose the most. This was decided before the experiments and was not changed to pass H3.
