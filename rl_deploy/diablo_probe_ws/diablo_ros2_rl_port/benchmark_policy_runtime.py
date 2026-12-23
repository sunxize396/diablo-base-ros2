#!/usr/bin/env python3
"""Compare float32 TorchScript CPU paths. No ROS, serial, model-file changes, or actuator I/O."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics
import sys
import time


def timing(values):
    ordered = sorted(values)
    return {"mean": statistics.mean(values), "p99": ordered[max(0,math.ceil(len(values)*.99)-1)],
            "max": max(values), "over_10ms": sum(v>10 for v in values)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--shadow-report", type=Path, required=True)
    parser.add_argument("--iterations", type=int, default=500)
    args = parser.parse_args()
    if not 50 <= args.iterations <= 5000:
        parser.error("--iterations must be in [50,5000]")
    report = {"scope": "Numeric/performance experiment only; no model file overwritten",
              "threads": 1, "iterations": args.iterations, "variants": {}}
    try:
        import torch
        torch.set_num_threads(1)
        torch.set_num_interop_threads(1)
        recorded = json.loads(args.shadow_report.read_text(encoding="utf-8-sig"))
        digest = hashlib.sha256(args.model.read_bytes()).hexdigest()
        if digest != recorded["model_sha256"]:
            raise ValueError("model differs from the recorded shadow run")
        report.update(torch=str(torch.__version__), model_sha256=digest, torch_build=torch.__config__.show())
        first = torch.tensor([recorded["first_prediction"]["candidate_obs_25"]],dtype=torch.float32)
        last = torch.tensor([recorded["last_prediction"]["candidate_obs_25"]],dtype=torch.float32)
        cases = [(torch.zeros((1,25)),torch.zeros((1,125))), (first,first.repeat(1,5)), (last,last.repeat(1,5))]
        generator = torch.Generator().manual_seed(20261024)
        for _ in range(7):
            obs = first.clone()
            obs[:,:3] += torch.randn((1,3),generator=generator)*0.02
            obs[:,9:13] += torch.randn((1,4),generator=generator)*0.05
            obs[:,13:19] += torch.randn((1,6),generator=generator)*0.05
            obs[:,19:25] = torch.randn((1,6),generator=generator)*3
            history = obs.repeat(1,5) + torch.randn((1,125),generator=generator)*0.005
            cases.append((obs,history))
        report["input_cases"] = "zero, recorded first/last repeated history, and 7 seeded synthetic perturbations; last full real history was not recorded"
        original = torch.jit.load(str(args.model),map_location="cpu").eval()
        with torch.no_grad():
            for i in range(30):
                original(*cases[i%len(cases)])
            expected = [tuple(t.detach().clone() for t in original(*pair)) for pair in cases]
            replay_error = (expected[1][0]-torch.tensor([recorded["first_prediction"]["raw_actions"]])).abs().max().item()
        report["first_prediction_replay_max_abs_error"] = replay_error
        if replay_error > 1e-4:
            raise ValueError("first prediction replay does not match recorded output")

        variants = (("original_no_grad","original","no_grad"),
                    ("original_inference_mode","original","inference"),
                    ("frozen_inference_mode","freeze","inference"),
                    ("optimized_inference_mode","optimize","inference"))
        for name, transform, context_name in variants:
            print("Benchmarking {}...".format(name),file=sys.stderr,flush=True)
            result = {}
            report["variants"][name] = result
            try:
                # Load independently: optimize_for_inference can mutate its argument.
                module = torch.jit.load(str(args.model),map_location="cpu").eval()
                if transform in ("freeze","optimize"):
                    module = torch.jit.freeze(module)
                if transform == "optimize":
                    module = torch.jit.optimize_for_inference(module)
                context = torch.no_grad if context_name=="no_grad" else torch.inference_mode
                max_error = 0.0
                with context():
                    for i in range(30):
                        module(*cases[i%len(cases)])
                    for pair, reference in zip(cases,expected):
                        output = module(*pair)
                        if not isinstance(output,(tuple,list)) or len(output)!=2:
                            raise ValueError("unexpected output structure")
                        for actual, target in zip(output,reference):
                            if tuple(actual.shape)!=tuple(target.shape) or not torch.isfinite(actual).all().item():
                                raise ValueError("invalid output shape or nonfinite values")
                            max_error = max(max_error,(actual-target).abs().max().item())
                            if not torch.allclose(actual,target,rtol=1e-5,atol=1e-5):
                                raise ValueError("float32 equivalence check failed")
                    durations = []
                    for i in range(args.iterations):
                        pair = cases[i%len(cases)]
                        started = time.perf_counter()
                        output = module(*pair)
                        durations.append((time.perf_counter()-started)*1000)
                result.update(status="EQUIVALENT_ON_TEST_CASES", max_abs_error=max_error, forward_ms=timing(durations))
            except Exception as exc:
                result.update(status="FAILED", error="{}: {}".format(type(exc).__name__,exc))
        report["status"] = "BENCHMARK_COMPLETED_REVIEW_REQUIRED"
    except Exception as exc:
        report.update(status="ERROR",error="{}: {}".format(type(exc).__name__,exc))
    print(json.dumps(report,indent=2,allow_nan=False))
    return 0 if report.get("status")=="BENCHMARK_COMPLETED_REVIEW_REQUIRED" else 2


if __name__ == "__main__":
    sys.exit(main())
