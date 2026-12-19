# Can measured scatter make two equal signals look different?

Use a [check.py report](../docs/CHECK.md#share-a-report) that the owner chose to share
after a Repeatability run. From the repository root with the project installed, run

```sh
PYTHONPATH=. python3 tests/synthetic_moves.py saved-check.json
```

Replace `saved-check.json` with the report path. The script reads the local file and
prints one line per Repeatability run. It never connects to a printer or writes settings.
Run numbers refer to positions in the report's `runs` list, starting at 1. For example,
if a Verify run comes first, the following Repeatability run appears as `Run 2`.

Each run supplies eight forward and reverse pairs from one motor at one speed. The
default calculation uses the recorded magnitudes, just as Tune does for its pair means.
We keep the original order, including disturbances shared by both moves of a pair.

For a separate experiment, add `--normalize`. It divides each reading by the median
for its direction. For example, 110 on the way out and 1,100 on the way back both
become 1.1 if the medians are 100 and 1,000. Giving both directions equal weight can
change which pair has the lower mean.

Imagine Tune comparing two copies of that motor with identical settings. Each copy
gets one pair per round. The first copy goes first in rounds 1 and 3 and second in
rounds 2 and 4.

- **Lower pair mean in all rounds?** Yes means one copy looked better in all four
  comparisons even though the settings never changed.
- **Passes direction and ratio checks?** Yes requires that same copy to be lower in both
  directions in every round and the overall ratio to show a gain at two decimal places.

The script skips an entire run if the series is incomplete or invalid, a move has clicks
or a reading falls at or below the resting 95th percentile. It exits with status 1 if
it skipped a run and 2 if it could not read the report or found no Repeatability runs.

This tests one sequence once. It preserves move order but does not model elapsed time,
changes of registers, scoring penalties or the search. It cannot estimate a failure
rate, recommend settings or tell whether Tune would save. For experiments with many
simulated trials, see [decision trials](DECISIONS.md).
