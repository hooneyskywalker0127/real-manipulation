# One command that says what of the pipeline this machine can run: the Python packages the three stages import, the GPU and
# its free memory, the model files, and (--load) the peak GPU memory of loading C-RADIO. Run it first on the Jetson (inside
# the ai_worker container), and on the PC to compare. Prints OK / MISSING per line, exits 1 if anything is missing.
#
#   python tools/jetson_check.py            imports + files only, nothing is put on the GPU
#   python tools/jetson_check.py --load     also loads C-RADIO v3-B (what find_by_text.py uses) and prints its peak memory
# GraspGenX and cuRobo are not loaded here: measure them by running the real pipeline with `tegrastats` open (Jetson) or
# nvidia-smi (PC); their peaks are the numbers that decide whether the three stages fit together.
import importlib
import os
import sys

GGX = os.environ.get("GGX", "/home/sehoon/Projects/GraspGenX")
HOME = os.path.expanduser("~")
MODULES = ["torch", "torchvision", "numpy", "scipy", "trimesh", "yourdfpy", "diffusers", "timm", "transformers", "open_clip",
           "torch_geometric", "hydra", "h5py", "yaml", "PIL", "warp", "curobo", "graspgenx",
           "einops", "scene_synthesizer", "fcl", "webdataset"]   # C-RADIO / e2e import these; missing on the Jetson 2026-11-23
FILES = [f"{GGX}/ext/graspgenx_checkpoints/release/gen/epoch_736.pth",
         f"{GGX}/ext/graspgenx_checkpoints/release/dis/epoch_1056.pth",
         f"{HOME}/.cache/torch/hub/checkpoints/c-radio_v3-b_half.pth.tar",       # C-RADIO weights, else torch.hub downloads
         f"{HOME}/.cache/torch/hub/NVlabs_RADIO_main"]                           # and the repo it loads them with
bad = 0


def line(ok, text):
    global bad
    bad += not ok
    print(("OK       " if ok else "MISSING  ") + text)


sys.path.insert(0, GGX)
for m in MODULES:
    try:
        line(True, f"{m} {getattr(importlib.import_module(m), '__version__', '')}")
    except Exception as e:                                     # a broken build raises more than ImportError
        line(False, f"{m}: {type(e).__name__}: {e}")
for f in FILES:
    line(os.path.exists(f), f)

import torch  # noqa: E402  (a missing torch was reported above; this raises then)
print(f"torch {torch.__version__}, CUDA build {torch.version.cuda}, python {sys.version.split()[0]}")
if torch.cuda.is_available():
    free, total = torch.cuda.mem_get_info()
    print(f"GPU {torch.cuda.get_device_name(0)}, capability {torch.cuda.get_device_capability(0)}, "
          f"free {free / 2**30:.1f} of {total / 2**30:.1f} GiB (a Jetson shares this with the CPU)")
else:
    line(False, "torch.cuda.is_available() is False")

if "--load" in sys.argv and torch.cuda.is_available():
    from curobo.examples.getting_started.feature_mapping import CRadioInference
    torch.cuda.reset_peak_memory_stats()
    CRadioInference(text_adaptor_name="clip")
    print(f"C-RADIO v3-B + clip text encoder loaded: peak {torch.cuda.max_memory_allocated() / 2**30:.2f} GiB")
sys.exit(1 if bad else 0)
