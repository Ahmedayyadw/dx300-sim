sand_step (handover=step): hung, killed after 1 h 56 min CPU. Empty log, no jsonl.
Repeat run with progress output: the post-stop rhs solve stops advancing in the sub-step starting at t = 1.175 s
(fill stop 1.05 s). Peak in the first samples after the stop, from a run cut at t = 1.15 s: 496 L/min
(arm 271, bucket 223); boom torque 151.6 -> 212.3 kNm.
clay_bumpless: solver failed at t = 1.3775 s ("Required step size is less than spacing between numbers"),
see clay_bumpless.log.
clay_step (handover=step, factor 1.0): no output after 450 s, stopped by timeout.
Also failing with the same step-size error: clay_bumpless at factor 1.072 and 1.12, gravel_bumpless at 1.072.
