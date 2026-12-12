#!/usr/bin/env bash
# One-command evaluation entry point:
#   1. cold-compile the C++ engine and run its native self test;
#   2. run the fast Python unit/semantics tests;
#   3. run the three independent verification tracks
#      (precision / business linkage / hard performance).
set -euo pipefail
cd "$(dirname "$0")"

export PYTHONPATH="$(pwd)/python${PYTHONPATH:+:$PYTHONPATH}"
export OMP_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1

echo "################################################################"
echo "# Step 1/3: cold compile"
echo "################################################################"
bash ./build.sh

echo
echo "################################################################"
echo "# Step 2/3: Python unit/semantics tests"
echo "################################################################"
python3 -m unittest discover -s tests -p 'test_*.py' -v

echo
echo "################################################################"
echo "# Step 3/3: three verification tracks"
echo "################################################################"
# The container exposes a single CPU; taskset makes the single-core
# requirement explicit when the scheduler allows it.
if command -v taskset >/dev/null 2>&1; then
  taskset -c 0 python3 python/run_all.py "$@"
else
  python3 python/run_all.py "$@"
fi
