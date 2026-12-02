#!/bin/zsh
# stall_sweep.sh BINARY OUTDIR PARALLEL [TESTLIST]
# Runs every enabled test of BINARY (or those in TESTLIST) under stall.py with RUN 0.03 and STALL (default 1.5),
# PARALLEL at a time, and lists the failures. BINARY must sit in a build tree's tests/ so it finds the IPOPT worker.
binary=$1 out=$2 parallel=$3 list=$4
stall=${0:A:h}/stall.py
mkdir -p "$out/logs"
if [ -n "$list" ]; then cp "$list" "$out/tests.txt"
else "$binary" --gtest_list_tests | awk '/^[^ ]/ {suite=$1} /^  / {print suite $1}' | grep -v DISABLED_ > "$out/tests.txt"; fi
< "$out/tests.txt" RUN=0.03 STALL=${STALL:-1.5} xargs -P "$parallel" -I{} sh -c \
  'r=$(python3 -I "$0" "$1" "$2" "$3/logs/$2.log"); echo "$2 $r" >> "$3/results.txt"' "$stall" "$binary" {} "$out"
grep -v ' exit 0 ' "$out/results.txt" | cut -d' ' -f1-4 > "$out/failed.txt"
echo "tests $(wc -l < "$out/tests.txt") results $(wc -l < "$out/results.txt") failed $(wc -l < "$out/failed.txt")"
