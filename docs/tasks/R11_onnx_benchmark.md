# R11: ONNX runtime benchmark ●● 🟢

**Suggested: anyone after T0. No motors.**

## Why
The walking policy (a neural network exported as `.onnx`) will run on the lower-body Pi at 50 Hz, next to the 200 Hz control loop. We have no measured number for how long one inference takes on a Pi 5, or how much it disturbs the control loop. That must be known before JP's policy runtime (J2) is built.

## Steps
1. **Install** onnxruntime in a virtual env: `python3 -m venv ~/venvs/ort && ~/venvs/ort/bin/pip install onnxruntime numpy`. Also try the C++ package (prebuilt aarch64 release) if Python is slow.
2. **A dummy model of the right size.** Ask JP for the policy's input and output sizes and layers (e.g. an MLP 3×512, ELU). Export one with PyTorch on a laptop, or build it with the `onnx` Python package.
3. **`tools/onnx_bench.py`**: 10 000 inferences, single-threaded (`intra_op_num_threads=1`), pinned to core 2 (`os.sched_setaffinity`). Report p50, p99, max and mean.
4. **Same run with the simulator running** (control thread on core 3), and compare the simulator's `max_wakeup_late_us` with and without the benchmark.
5. If the policy uses history (an LSTM, or stacked observations), benchmark that shape.

## Done when
- [ ] A table in NOTEBOOK: p50/p99/max inference time, alone and with the simulator; the control loop's lateness with and without.
- [ ] A recommendation: Python or C++, threads, core.

## Watch out
- Set the thread counts explicitly. ONNX Runtime uses all cores by default, and that steals core 3 from the control loop.
