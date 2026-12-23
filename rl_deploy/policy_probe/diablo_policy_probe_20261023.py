#!/usr/bin/env python3
"""CPU TorchScript compatibility probe; no ROS, serial, or robot commands."""
import argparse
import hashlib
import json
import math
import platform
import statistics
import sys
import time
from pathlib import Path


def positive_int(value):
    value = int(value)
    if not 1 <= value <= 10000:
        raise argparse.ArgumentTypeError("must be between 1 and 10000")
    return value


def percentile(values, fraction):
    ordered = sorted(values)
    return ordered[max(0, math.ceil(fraction * len(ordered)) - 1)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path, help="explicit trusted TorchScript .pt path")
    parser.add_argument("--threads", type=positive_int, default=1)
    parser.add_argument("--warmup", type=positive_int, default=30)
    parser.add_argument("--iterations", type=positive_int, default=300)
    args = parser.parse_args()
    report = {
        "probe": "diablo_policy_probe_20261023",
        "machine": platform.machine(),
        "python": platform.python_version(),
        "model": str(args.model.resolve()),
        "synthetic_inputs": {"obs": [1, 25], "history": [1, 125], "values": "all zeros"},
        "scope": "CPU numeric inference only; no ROS or robot connection",
        "status": "FAIL",
    }
    stage = "model_file"
    try:
        if not args.model.is_file():
            raise FileNotFoundError(str(args.model))
        report["sha256"] = hashlib.sha256(args.model.read_bytes()).hexdigest()
        stage = "torch_import"
        import torch

        report["torch"] = str(torch.__version__)
        torch.set_num_threads(args.threads)
        torch.set_num_interop_threads(1)
        report["threads"] = torch.get_num_threads()
        stage = "torchscript_load"
        model = torch.jit.load(str(args.model), map_location="cpu")
        model.eval()
        obs = torch.zeros((1, 25), dtype=torch.float32)
        history = torch.zeros((1, 125), dtype=torch.float32)

        def check(output):
            if not isinstance(output, (tuple, list)) or len(output) != 2:
                raise ValueError("expected (actions, latent) pair")
            for name, tensor, shape in zip(("actions", "latent"), output, ((1, 6), (1, 4))):
                if not isinstance(tensor, torch.Tensor) or tuple(tensor.shape) != shape:
                    raise ValueError("unexpected {} shape/type: {}".format(name, type(tensor) if not isinstance(tensor, torch.Tensor) else tuple(tensor.shape)))
                if not torch.isfinite(tensor).all().item():
                    raise ValueError("{} contains NaN/Inf".format(name))

        stage = "warmup_forward"
        with torch.no_grad():
            for _ in range(args.warmup):
                output = model(obs, history)
                check(output)
            stage = "timed_forward"
            durations = []
            for _ in range(args.iterations):
                started = time.perf_counter()
                output = model(obs, history)
                durations.append((time.perf_counter() - started) * 1000.0)
                check(output)
        report["output_shapes"] = [list(t.shape) for t in output]
        report["last_synthetic_output"] = [t.tolist() for t in output]
        report["forward_only_ms"] = {
            "mean": statistics.mean(durations),
            "p50": percentile(durations, 0.50),
            "p95": percentile(durations, 0.95),
            "p99": percentile(durations, 0.99),
            "max": max(durations),
        }
        report["iterations"] = args.iterations
        report["status"] = "PASS_NUMERIC_ONLY"
        report["limitation"] = "Excludes sensor/ROS/controller/serial latency; does not validate 100 Hz control or physical policy behavior."
    except Exception as exc:
        report["failed_stage"] = stage
        report["error"] = "{}: {}".format(type(exc).__name__, exc)
    print(json.dumps(report, ensure_ascii=True, indent=2))
    return 0 if report["status"] == "PASS_NUMERIC_ONLY" else 2


if __name__ == "__main__":
    sys.exit(main())
