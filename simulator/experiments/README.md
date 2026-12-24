# Adding an experiment

Analog Lab runs two independent receivers on identical samples. By default A and B both run upstream. Selecting an experiment changes B. Synthetic inputs also have a separate clean reference for scoring. Recorded IQP1 samples have no clean reference.

## Try it in five minutes

1. Stop the lab. Copy the entire [example folder](../lab/example/) to `simulator/experiments/example/`. You should have `experiments/example/experiment.json` directly inside the new folder.
2. Use your usual [Start launcher](../README.md#start-with-docker). Select **Monochrome example**, the moving chart and the clean preset.
3. Set **Desaturation** to 0% and click **Run benchmark**. The changed interval count should be zero. Repeat at 100%. B should be gray while A retains color. The live player labels each side. Only the saved experiment report randomizes the playback order.
4. Compare the latency table too. Even with identical pixels at 0%, a whole-field method can wait for the rest of the field before releasing its first lines.

The server scans `simulator/experiments/*/experiment.json` when it starts. The first comparison compiles the selected method locally. Stop and start again after edits to rebuild the Docker image and clear cached binaries. Only run trusted C sources.

## Make it yours

Rename the copied folder and set `id` in [experiment.json](../lab/example/experiment.json) to match. For example, use `noise-reduction` in both places. Replace the display name and description. Use 1–48 lowercase letters, digits, underscores or hyphens, beginning with a letter. The ID `upstream` is reserved.

| File | What to change |
| --- | --- |
| `experiment.json` | Set the stage, methods, source filenames and optional strength slider. The UI reads this manifest automatically. |
| [experiment.h](../lab/example/experiment.h) | Connect your code to the receiver. Reset private state in `lab_reset`, including after a gap. |
| [mono.c](../lab/example/mono.c) | Replace the example with your algorithm. If you rename the file, update `sources` and the adapter. |
| `README.md` and tests | Explain what should improve, how to reproduce it and what could regress. |

Choose one processing stage. The strings below are the exact manifest values.

| Stage | Methods | Implementation |
| --- | --- | --- |
| `picture` | `["field"]` | Forward samples to upstream in `lab_process`. Apply the filter to a copy of the decoded field in `lab_picture`. |
| `packet` | `["packet"]` | Change how `lab_process` handles phase samples. Return the original picture from `lab_picture`. |
| `picture` | `["field", "rows"]` | Keep the field version and add [rows.h and rows.c](../lab/stream/README.md#integration). Direct comparison then runs the whole-field method on A and streaming on B. |

List local C filenames in `sources`. Headers and `rows.c` are handled separately. The streaming build compiles `rows.c` independently of the field sources. Picture experiments support one optional slider named `strength`. Its browser range is 0–100 and C receives 0–1. Without the slider the browser passes 1. No UI or Docker registration is required.

## Verify your change

The live player uses the same adapter and sources as the native field or packet method. Set the optional `preview_metric` to `luma` (default), `chroma` or `large` for the live graph. A picture adapter must process a copy in `lab_picture`. Only the native benchmark runs a streaming method. Keep preview sources freestanding for Clang's wasm32 target. A failed preview build still allows native runs.

From the repository root, with Docker running and the example copied, run these commands. Replace `example` with your folder ID for your own trial.

```sh
docker compose -f simulator/compose.yaml run --rm --build -T lab python3 simulator/lab/run.py --trial simulator/experiments/example --preset clean --fields 12 --strength 0 --out /tmp/demo
docker compose -f simulator/compose.yaml run --rm -T lab python3 simulator/lab/run.py --trial simulator/experiments/example --preset clean --fields 12 --strength 1 --out /tmp/demo
```

Each command prints scores and removes its temporary container. For saved reports use the browser. Repeat with `--pal`, a weak preset and `--gap 4 15360` to exercise PAL, noise and missing samples. Compare matched intervals, picture error and modeled row latency together. A positive B−A delay means B took longer. See [scoring and timing](../lab/README.md) for interpretation.

For an integration test, pass the trusted folder to `python3 simulator/lab/check.py --trial simulator/experiments/example`. The runner verifies upstream isolation and, where supported, consistency between field, streaming and comparison runs. An optional `checks.py` in that folder defines `verify(test, sample, result, fields)`. Use the unittest assertions on `test` and call `sample("unique-tag", "--fields", 12)` for additional cases. The default result and field records cover 14 breakup intervals. Streaming trials can also define `verify_rows(test, streaming, comparison, fields, pal)` for method-specific expectations. The test command executes this Python code only for explicit trial paths. Browser discovery never imports it.

If the trial is missing, check the directory depth and the [manifest validator](../lab/experiments.py). A missing manifest is skipped. Invalid manifests produce warnings. Compilation errors appear when running the selected method.
