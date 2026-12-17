set -eo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 plot.py | tee stats.txt
python3 review.py | tee sections.txt
python3 check.py | tee consistency.txt
