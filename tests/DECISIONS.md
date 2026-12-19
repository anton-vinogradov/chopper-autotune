# How often does a noisy reading change the decision?

From the repository root, with the project and pytest installed, run the following command.
It uses simulated measurements, a fake Klipper and temporary files. It never connects to a printer.

```sh
PYTHONPATH=. python3 tests/decision_trials.py --trials 1000 > decisions.csv
```

Each row counts 1,000 trials with seeds 0 through 999. Compare the rows separately.
They reuse seeds and give no estimate of the failure rate on a printer.

## What changes between trials

Tune compares the TMC2209 defaults against TOFF 4 at 98 mm/s. All other fields stay fixed.
The same input goes through the project’s descent, rechecks, final comparison and winner checks.
Only a changed result reaches the two alternative decisions about saving.

| Case | True vibration relative to the original |
| --- | --- |
| equal | No change |
| better | 15% lower everywhere |
| slight | 2% lower everywhere. The ranking penalty for TOFF 4 can outweigh this gain. |
| split | 15% lower except for a 2% increase on the return at 98 mm/s |
| reverse | Same increase at 50 mm/s instead |
| tradeoff | Motor B ratios from [#180](https://github.com/anton-vinogradov/chopper-autotune/issues/180#issuecomment-7788203828) at 50 and 98 mm/s. We assume a tie at 26 mm/s. |

These are synthetic magnitudes above the noise floor with no clicks.
The tradeoff uses the published percentages, without reproducing the physical motor or the weak signal at 26 mm/s.

Each attempt gets uniform scatter of ±3% independently (`independent`) or shared by two consecutive moves (`shared`).
The `warming` model adds ±1% independent and ±2% shared scatter to a linear rise of 3% per 100 attempts.
The `loss` model also drops 2% of captures in expectation. Tune retries once. Verify stops on the first loss.

## Reading the counters

- `trials` is the sum of `incomplete`, `unchanged` and `changed`. A `false_pick` changes the registers without lowering the true mean at 98 mm/s.
- `auto` counts changes eligible for automatic saving with explicit SPEED=98. A `false_auto` fails to improve at least one direction at 98. A tie counts. `auto_harm_elsewhere` counts an increase at 26 or 50. These risks can overlap. `auto_extra` applies the same guard to the same readings with an extra peak at 50. The experiment supplies the peak directly and does not simulate a scan or an upload.
- In the separate manual path every changed candidate gets fresh Verify moves at 26, 50 and 98 mm/s. Divide `keep`, `unclear` and `lower` by `changed`. The first counts an increase in all four rounds in any direction at any tested speed. The last requires a decrease throughout. `lost_verify` is part of `unclear`.
- `false_warning` counts keep decisions without a true increase anywhere. `missed_harm` counts a true increase without a keep decision, including unclear results. Only `false_lower` claims improvement despite a tie or increase somewhere.
- `new_confirmation` counts how often the original Save command would require a new confirmation after Verify. An inconclusive first comparison warns the owner. It does not by itself block the original Save.

Run `python3 -m pytest -q tests/test_decision_trials.py` to check the controls. With [Klipper sources](fetch_klipper_sources.sh) present, the tests also compare the automatic decision with writes and restarts on a virtual printer.
