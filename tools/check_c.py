"""Report whether the planner's three C hot loops compile and load."""
import os, shutil, subprocess, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "python"))
cc = os.environ.get("CC") or "gcc"
path = shutil.which(cc)
print("compiler:", cc, "->", path)
if path:
    print(subprocess.run([path, "--version"], capture_output=True, text=True).stdout.splitlines()[0])
    src = os.path.join(HERE, "..", "python", "mission", "_path.c")
    r = subprocess.run([path, "-O3", "-march=native", "-shared", "-fPIC"]
                       + (["-static-libgcc"] if os.name == "nt" else [])
                       + ["-o", os.path.join(HERE, "_check.so"), src, "-lm"],
                       capture_output=True, text=True)
    print("test compile:", "ok" if r.returncode == 0 else "FAILED\n" + r.stderr[-2000:])
from mission import guidance, rollout, search_terms
for name, f in (("_path.c", guidance._lib), ("_rollout.c", rollout._rlib), ("_mc.c", search_terms._mclib)):
    print(f"{name}: {'compiled and loaded' if f() else 'NOT loaded (NumPy fallback)'}")
