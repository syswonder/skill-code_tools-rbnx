# code_tools

Python tools for Executor `run_python` steps: sensing and actuation, 3D perception, top-down grasping and geometry. The skill is [CAPABILITY.md](CAPABILITY.md) plus the `code_tools` Python package. It runs no process.

## Install on the Executor host

Use Python 3.11–3.13, uv and a matching Robonix checkout. With `rbnx` on PATH, run in this package before `rbnx boot`.

```sh
rbnx setup /absolute/path/to/robonix
bash scripts/build.sh
export ROBONIX_EXECUTOR_PYTHON="$PWD/.venv/bin/python"
# For robot calls, reuse the deployed primitive's client modules.
export PYTHONPATH="/absolute/path/to/primitives/tiago/rbnx-build/codegen/proto_gen${PYTHONPATH:+:$PYTHONPATH}"
```

The script runs `uv sync --frozen` and adds the checkout's Python SDK to the virtual environment via `robonix.pth`. Rebuild after moving either tree. Local geometry and offline perception need no robot. To import `code_tools` in isolated shell scripts, use the same Python executable explicitly or prepend its bin directory to PATH. Disable both shell and Python execution on public deployments.

## Register

List the repository under `skill` in `robonix_manifest.yaml`.

```yaml
skill:
  - name: code_tools
    url: https://github.com/syswonder/skill-code_tools-rbnx
    branch: main
```

Then run `rbnx build` and `rbnx boot`. Soma registers the manual as `code_tools` in `robonix/skill/code_tools` and removes it on `rbnx shutdown`. This needs a Robonix release that accepts a skill without `start`.

Check `rbnx caps -v`. Pilot reads the manual with `read_capability_doc` and `{"provider_id":"code_tools"}`. In a `run_python` step try `from code_tools import robot` and `print(robot.measure_distance([0,0,0], [.03,.04,0]))`. Later steps in the session retain imports and arrays.

Use one matching gRPC primitive per contract. The arm must use base_link for TCP targets and feedback. RGB-D requires identical timestamps for colour, depth, intrinsics and extrinsics. Missing or ambiguous providers raise an error. Do not start background robot actions. Cancellation can interrupt a call while the device is still moving. Check device state before issuing another command.

For large camera frames, set ROBONIX_GRPC_MAX_RECEIVE_MESSAGE_BYTES in the Executor environment before boot. An uncompressed 1920×1080 RGB frame needs more than the default 4 MiB. For example, use 8388608 bytes for an RGB8 frame of that size.

## Models and validation

SlimSAM runs on the CPU using ONNX Runtime. The [Apache-2.0 weights](https://huggingface.co/Xenova/slimsam-77-uniform/tree/5850ab45f587c112167512ffef949107115e26a0/onnx) are downloaded on demand and checked against pinned SHA-256 digests. Set CODE_TOOLS_MODEL_URL to an ONNX mirror directory if needed. The cache defaults to ~/.cache/code_tools/slimsam-77-uniform. Set CODE_TOOLS_MODEL_DIR to override it. To populate the cache before going offline, run `.venv/bin/python scripts/download.py`. A failed load raises an exception. Correct the cause and retry `code_tools.start_model()`.

```sh
.venv/bin/python -m unittest discover -s tests -v
CODE_TOOLS_MODEL_DIR="$HOME/.cache/code_tools/slimsam-77-uniform" .venv/bin/python -m unittest discover -s tests -v
```

Setting CODE_TOOLS_MODEL_DIR enables real segmentation. The second command uses the default cache. [An observation example](examples/observe.py) runs against a deployed RGB-D camera. [A local example](examples/geometry.py) needs no robot.

This package follows the [MAESTRO program loop and tool names](https://github.com/penn-pal-lab/maestro/tree/e60d326233a238ddc496bf7a08acb7a278e9e66d). Pilot supplies image points and selects the next RTDL leaf. Use calibrated depth instead of estimating stereo disparity. The single vertical grasp assumes an unobstructed approach and a compatible TCP. The package provides no collision planner or automatic recovery motion.
