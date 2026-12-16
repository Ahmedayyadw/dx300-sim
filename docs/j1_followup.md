# J1 follow-up to d4c6b9c

## Recovery and plan

Fetched feature branch, confirmed draft PR 41 to master, verified 143 archive
additions and four modifications by blob ID. Preserve three extra historical
run rows locally. The merge-base diff at d4c6b9c contains 1,486 files,
568,150 insertions and 93 deletions. STEP accounts for 364,983 insertions
and CSV for 186,866. Use git diff --numstat origin/master...d4c6b9c.
The earlier +607,704 figure remains unreproduced. No deletion.

Test the signal convention and full link estimator on the previous stress
moves, isolate saturation in ADRC, audit pump regulation, then check the
loaded replay with independently calculated loads. Preserve historical
models, data, and criteria. Keep training and 100-move evaluations off.
