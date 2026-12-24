# Analog Lab experiments

When asked to try a receiver improvement, start with the [experiment guide](experiments/README.md) and the [working example](lab/example/). Run commands from the repository root.

## Where changes belong

- For a new trial, copy `simulator/lab/example/` into `simulator/experiments/<id>/`. Match the manifest ID to the folder. Keep the algorithm, headers, tests and a short README together there. Leave the example available as a template.
- For an existing trial, inspect its manifest and adapter before editing. Choose a packet, picture or streaming implementation using the guide. Keep upstream A and the clean reference independent. Never feed the reference, known impairment schedule or expected score into the candidate.
- Discovery is automatic. Avoid adding per-experiment branches to the UI, runner, Dockerfile or launchers. The [validator](lab/experiments.py) defines the supported manifest fields. New control types and new processing stages require lab changes.
- Scope experiments to the simulator. Changes to the installed receiver or firmware are separate work.

## Check the result

1. Stop and start the lab after edits. Confirm the trial appears, baseline still runs, and changing a control changes the intended output. A browser refresh alone preserves the cached build.
2. Use identical inputs, seed, standard and bandwidth for comparisons. Check NTSC and PAL, clean and impaired input, and a sample gap. Test zero-strength bypass where supported. Add a focused check for the intended effect and a regression such as lost detail, slower recovery or color trails.
3. Use the [Docker commands](experiments/README.md#verify-your-change) for a smoke test. Keep algorithm-specific assertions in the experiment’s optional `checks.py`. Run them with `check.py --trial` only for trusted code.
4. Report the settings, valid interval counts, quality change and B−A latency change. Separate buffering from modeled host timing. Do not infer on-goggles latency from the simulator.
