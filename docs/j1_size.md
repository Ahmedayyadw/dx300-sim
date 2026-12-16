# Repository size audit • 17 December

At 00429c0 the merge base was 6b73e95. The GitHub API before pushing
the overnight commits confirmed +568,150 / −93 at d4c6b9c. At the local
checkpoint Git reported +568,874 / −93. Run `python -m tools.j1_size`
to repeat the inventory for the current HEAD. Categories use file extension.
Bytes count full current blobs per changed path, without Git compression.

| Category | Paths | Binary | Added lines | Deleted | Bytes |
|---|---:|---:|---:|---:|---:|
| CAD | 50 | 27 | 364983 | 0 | 67354570 |
| Numerical files | 94 | 6 | 186910 | 5 | 72930687 |
| Figures and documents | 231 | 231 | 0 | 0 | 17993261 |
| MATLAB models/apps | 15 | 15 | 0 | 0 | 2033392 |
| Documentation | 29 | 1 | 4867 | 53 | 309614 |
| Source | 149 | 0 | 8683 | 35 | 434046 |
| Metadata and other | 933 | 0 | 3431 | 0 | 124296 |
| Total | 1501 | 280 | 568874 | 93 | 161179866 |

The three chassis STEP files SSMB, surf_yellow and Name_Default add
203,114, 98,940 and 32,496 lines respectively. The slow3 and halfstep
motion CSVs add 51,723 and 32,003. Among changed paths 428 blob occurrences
repeat another blob. Shared project resources can require distinct paths.

Before the inventory script itself, 233,721 additional untracked text lines
were estimated by rejecting files with a NUL in the first 8,000 bytes and
counting LF plus unterminated final lines. Numerical files accounted for
208,059, including five 38,203-line local motion CSVs. The working tree had
three additional tracked historical run rows. Combined estimate **802,598**
differs by 268 from the reported 802,330. The interface snapshot and its
rules are unavailable. The combined estimate is consistent with an interface
including untracked work. It is not the GitHub PR size.

No tracked dependency installation, slprj, slxc, bytecode cache or recovery
directory was identified. Existing ignore rules cover those outputs or their
parents, training checkpoints and local runs except runs.csv. Recovered
local files include research scripts, logs, compressed results and MATLAB
models. Preserve them. Do not blanket-ignore CSV, STEP or SLX. Keep new
high-rate diagnostics in runs/ with a committed generator and compact
summary. Audit references and reproduce from a fresh project before
considering any future deduplication. No data or history removed.
