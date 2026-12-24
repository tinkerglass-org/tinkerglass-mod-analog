# Analog Lab

Use the live player to explore a signal, then run a native benchmark on the same source and settings. The lab starts with two copies of the upstream receiver. Optional experiments can change one path while the clean reference stays independent.

**Adding a receiver experiment?** [Run the monochrome example and build your own](experiments/README.md). Coding agents can start with [AGENTS.md](AGENTS.md).

## Start with Docker

Install Docker Desktop or Docker Engine with Compose v2 and Linux containers. Clone this repository and open `simulator/`. The launchers use a local Docker socket or Windows named pipe. No server account or SSH configuration is required.

| System | Start | Stop |
| --- | --- | --- |
| Windows | Double-click **Start Analog Lab.bat** | **Stop Analog Lab.bat** |
| macOS | Double-click **Start Analog Lab.command** | **Stop Analog Lab.command** |
| Linux | Open `start.sh` as a program or run `./start.sh` | Run `./stop.sh` |

If needed, use `sh start.sh` and `sh stop.sh` on macOS or Linux. On Linux, start Docker Engine first if you use it instead of Docker Desktop. The launchers use your local Docker context. Compose publishes the lab on host loopback and uses a dedicated bridge with direct container-to-container traffic disabled.

The first build downloads Debian, Python, GCC, Clang, LLD and FFmpeg. Later builds reuse Docker's cache. Installed experiments are discovered at startup. Docker assigns an available loopback port and the launcher opens the browser when the server is healthy. If no browser opens, run `docker port tinkerglass-analog-session 8765/tcp` and open the printed address with `http://`. The port can change after a restart. Launching again while the lab is running reopens that session.

1. Try the Acadia clip. Adjust **Signal conditions**, pause, step, drag the wipe or inspect the clean reference. The experiment menu beside the logo shows **Baseline check** on a fresh clone. Matching pictures are expected.
2. Select **Run benchmark**. The adjacent settings button controls intervals, bandwidth, clock drift, receiver methods, row budget, loss events and exports. A benchmark starts at the beginning of the input. Its first run compiles the selected receiver locally.
3. Read quality scores and B minus A delay below the player. Expand **Playback and full report** or download the HTML, CSV or JSON files. Each completed run gets a new folder in `simulator/results/`. A four-case comparison appears only after all four cases finish. Reports can include preview footage and optional PHASE8 exports. Uploaded inputs are temporary.

Use **Stop lab** in the browser or the Stop launcher to end the session for all tabs. Repeated requests let the active benchmark finish. Keep the tab that started the run open to see its final scores and saved folder. For playback after shutdown, open the saved `report.html` directly.

Closing the last tab also stops the lab after a 15-second grace period for refreshes. A crashed or suspended tab expires after three minutes without a heartbeat. If no browser connects, the timeout is five minutes. The Stop launcher falls back to stopping the container if the server is unreachable.

Docker removes the launcher container. Saved results, the cached image and the empty project network remain. A hard interruption can leave a hidden `.incomplete-*` folder in `results/`. Only completed runs appear as `lab-*`.

## Manual Compose sessions

Stop the launcher session before switching to manual development. The launcher handles Linux file permissions automatically. For manual Linux builds, create `results/` and set the container user first.

- With rootless Docker, use `export LAB_USER=0:0`. Container root maps to your unprivileged host user.
- With a standard Linux Docker Engine, use `export LAB_USER="$(id -u):$(id -g)"`.

Run `docker compose up --build` from this folder. Manual sessions stay up until you stop them with `docker compose down`, which removes the container and project network.

To run the test suite in a running container, use

```sh
docker compose exec lab python3 simulator/lab/check.py
```

## Start without Docker

From the repository root on Linux or WSL, with Python 3.10+, a C11 compiler, Clang with wasm-ld for the live player and FFmpeg with libx264 for video, run

```sh
python3 simulator/lab/web.py
```

On Windows use `wsl --exec python3 simulator/lab/web.py`. Open [Analog Lab](http://127.0.0.1:8765). The native CLI can run chart benchmarks without WebAssembly or FFmpeg.

## Using the lab

The browser uses a lightweight WebAssembly preview with one simulated FM path. It scores unscaled decoder fields and can skip source positions to follow the video clock. Picture experiments operate on a copy of the upstream field. Packet experiments process phase samples independently. Preview exports describe these live observations.

The native benchmark starts from the beginning. Synthetic runs use the selected source, standard, seed and channel settings with four simulated antenna paths. IQP1 replay uses recorded samples. Both receiver paths get the same phase bytes, keep separate decoder and picture histories, and run upstream picture filtering and scaling.

The benchmark uses the selected experiment and strength. Preview bypass selects upstream on both sides. For streaming, choose the native method in benchmark settings. The live player keeps showing the field version. Native events, bandwidth, clock drift and timing apply to benchmarks only. Expect the two models to give different scores.

- Use the moving chart to measure detail, motion and OSD agreement. Select **Run chart at both standards and bandwidths** in benchmark settings to compare NTSC and PAL at 10 and 20 MHz with one seed. The case selector switches reports. Matrix CSV summarizes all four.
- Try the Acadia sample, a local image or a video. Local media is center cropped to 4:3 and sampled by the browser at field times. A still repeats. For reproducible video decoding across browsers use the [command line](lab/README.md).
- Choose the original standard in the player and select **Replay IQP1** from the source menu for [packetized captures](lab/replay/README.md). Choose bandwidth and packing. Capture replay is native only. The player keeps its synthetic source. Headerless IQ is unsupported. Exported PHASE8 includes warmup and needs **Lab export** on replay. No reference scores are available for recordings.
- Inspect previews side by side or drag the wipe. The amplified difference includes video compression artifacts. The benchmark counts differences in uncompressed output both across all intervals and among matched intervals. During signal loss the overall count can include stale or misaligned pictures. Check the matched count before interpreting quality scores.

The browser accepts 1–240 intervals and IQP1 files up to 512 MiB. The standalone Python server uses temporary storage unless started with `--results DIRECTORY`. Download temporary reports before stopping with Ctrl+C.

## Optional experiments

With no experiments installed, **Run benchmark** exercises independent copies of upstream and scores both against a clean reference on synthetic inputs. The baseline is useful for evaluating RF conditions and measuring timing variation.

The server discovers trusted manifests under [experiments](experiments/README.md) at startup. Stop and start the lab after adding one. A contribution only adds its own folder. For the native CLI, pass a folder with `--trial` to restrict the selection.

The report shows signed changes (B minus A) in mean, approximate p99 and worst modeled row latency, mean buffering and late-row percentage. The graph tracks mean delay by interval. Delay starts at phase input and ends when scaled rows are ready. It includes waiting for more input, host processing and queueing. RF processing, USB transport, panel pacing and scanout are outside the model. Each output row has equal weight. The timing CSV and matrix use microseconds, and summary.json includes the deltas and interval series. Unequal output counts and host load can affect comparisons. No-output intervals are gaps, never zero-latency samples.

Choose upstream vs whole field, upstream vs streaming, or compare the two methods directly where available. The live player labels A and B. The optional blind comparison in the saved report randomizes left and right until you reveal the result. Restart the server after editing C sources to rebuild cached binaries.

See [tests, timing and scoring](lab/README.md) and [RF controls](lab/rf/README.md). [AGENTS.md](AGENTS.md) provides simulator-specific guidance for coding agents.

## Sample video and licensing

The only bundled video is `acadia.mp4` (2,414,464 bytes). It is a silent 10-second excerpt starting at 5.25 seconds from [Acadia B-Roll: Peaks and Scenery](https://npgallery.nps.gov/AssetDetail/a84245c3-7109-46a0-bf28-0165a464c515). Credit: NPS Video. The National Park Service marks the source **Public domain:Full Granting Rights**. The excerpt was scaled to 640 × 360 at 24 fps with adjusted contrast and saturation. The moving test chart is generated in C.

Simulator code is AGPL-3.0-or-later. See [LICENSE](../LICENSE), [NOTICE](../NOTICE), [THIRD-PARTY-NOTICES](../THIRD-PARTY-NOTICES) and [view/LICENSE.OpenDJI](../view/LICENSE.OpenDJI). toolya — https://toolya.dev
