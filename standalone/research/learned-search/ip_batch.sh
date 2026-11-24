#!/bin/zsh
# Generates IP tier maps for a seed range, then runs the unanchored oracle on each map one solve at a time
# (so its times are not measured under parallel load), then writes report.md.
#
# research/learned-search/ip_batch.sh OUT FIRST_SEED LAST_SEED [JOBS] [ORACLE_SECONDS]
set -e
STANDALONE=${0:A:h:h:h}
OUT=${1:A}; FIRST=$2; LAST=$3; JOBS=${4:-3}; ORACLE_SECONDS=${5:-30}
PYTHON="$STANDALONE/../.venv-guidance/bin/python"
export PKC_IPOPT_PYTHON="$PYTHON" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PKC_NATIVE_CORE="$STANDALONE/build/native/cpp"
GENERATE="$STANDALONE/build/learned-search/ip_generate"
mkdir -p "$OUT"
seq $FIRST $LAST | xargs -P $JOBS -I{} "$GENERATE" --seed {} --out "$OUT/seed{}" --standalone "$STANDALONE" \
  --python "$PYTHON" >> "$OUT/generate.log" 2>&1
cd "$STANDALONE"
for seed in $(seq $FIRST $LAST); do
  "$PYTHON" -B -m tools.profiling.run --input "$OUT/seed$seed/map-open.json" --output "$OUT/seed$seed/oracle" \
    --seconds $ORACLE_SECONDS --profile-mode bookkeeping > "$OUT/seed$seed/oracle.log" 2>&1 \
    || echo "oracle failed for seed $seed" >> "$OUT/generate.log"
done
"$PYTHON" -B research/learned-search/ip_report.py "$OUT"
