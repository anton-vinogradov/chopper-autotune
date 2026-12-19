# Which search finds an improvement within a move limit?

A useful result must pass a fresh Verify and reduce the simulated vibration in both directions at 26, 50 and 98 mm/s. The search sees only disturbed readings. After the decision, the experiment checks every combination on the clean grid to see whether a useful change was possible.

From the repository root, with the project and pytest installed, run the following command. It needs no printer.

```sh
PYTHONPATH=. python3 tests/search_trials.py --seeds 48 > search.csv
```

Group the rows by `cap`, `noise` and `method`. Compare methods on matching `driver`, `seed` and `shape`. Each group covers 384 cases. For the fixed list, rerun with a different `--profile-seed` to see how much the order matters.

## Where the moves go

All four methods start with the driver defaults. The speeds are already known. The cap excludes scanning, parking and setup. It includes every attempted measurement, even when the sensor misses a capture.

| Method | How it chooses candidates | Combinations at 160 moves | At 256 |
| --- | --- | ---: | ---: |
| `descent` | Follow the project's search order and rank by its penalized score at 98 mm/s | 42 | 90 |
| `shortlist` | Start the same way. Measure the original and the top 5 or 11 alternatives at the other two speeds | 18 | 54 |
| `multispeed` | Follow the project's search steps using all three speeds at every point | 10 | 26 |
| `profiles` | Measure a fixed random list at all three speeds. Shuffle once per driver with seed 180 by default | 10 | 26 |

The table shows upper bounds including the original, with no moves set aside for retries. A descent can converge early. Its first nine points vary only TBL and TOFF. At 160 moves, `multispeed` barely starts HSTRT.

For a three-speed ranking, divide each mean by the original mean at that speed and direction. Minimize the largest of the six ratios. The penalized score at 98 breaks ties.

Freeze the top three and take two more pairs per finalist at the ranking speeds. Rerank just those three using all their readings. Live Tune can recheck new leaders. Here the fixed list bounds the cost.

A challenger must beat the original in four new paired rounds at 98 using the project's final score (16 moves). Only then does Verify compare all six conditions on 48 fresh moves. An early stop leaves the unused moves unspent.

## Signals and limits

Each driver has a grid of TBL 1–3, TOFF 2–4, HSTRT 1–7 and HEND 0–6. TMC2240 also varies TPFD from 2 to 6. This gives 441 settings for TMC2209 and 2,205 for TMC2240.

The synthetic vibration has one minimum shared by all conditions (`common`), one per speed (`speed`), or separate minima by speed and direction (`mixed`). The fourth model (`two_wells`) takes the lower of two curves with different register interactions. Signals stay above the noise floor. These models say nothing about clicks, print quality or the frequency of such cases on a printer.

Each method starts with the same sequence of disturbances for a given seed. Compare `clean` with the [noise models](DECISIONS.md). Both `reserved` and `loss` set aside six moves for retries. Compare `warming` with `reserved` to isolate the smaller search. Compare `reserved` with `loss` to see what missing captures cost. Tune can retry once per move. Verify stops on the first loss.

## Reading the CSV

- `moves` counts attempted captures. `probes` counts distinct register sets tried. `point` is the index in the driver's grid of the candidate in the Verify report. Without a report, it points to the original.
- `unchanged` means the original won or the challenger lost the final. A second failure on a Tune move gives `lost_tune`. A missing Verify capture gives `lost_verify`. Running out of moves gives `exhausted`.
- On complete comparisons, Verify reports `keep` for a consistent increase, `lower` for a consistent decrease everywhere, or `inconclusive` otherwise.
- Sum `useful` and divide by the sum of `possible` to see how often a method found and confirmed an available improvement. A `false_lower` means Verify reported lower despite a tie or increase somewhere.
- `worst_change` is the largest true percentage change for `point`. Positive means worse. `gain` assumes the owner adopts only a `lower` result. It reverses the sign of that change and counts all other decisions as zero. Average it over every case to include missed opportunities and harmful choices.
