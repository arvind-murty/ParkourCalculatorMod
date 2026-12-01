#!/bin/zsh
# Records on/off and the checker on every acceptance case (work-only copies), from standalone/.
# usage: acceptance.sh CASES_DIR OUT_DIR (CASES_DIR: work-only copies of the acceptance cases)
set -u
cases=$1 out=$2
for c in $cases/*.json; do
  name=${c:t:r}
  [[ $name == real11-extended-anchors ]] && continue
  d=$out/$name; mkdir -p $d
  build/native/cpp/pkc_solve --input $c --output $d/on.json.gz --records $d/records.jsonl > $d/on.out 2> $d/on.err; on=$?
  build/native/cpp/pkc_solve --input $c --output $d/off.json.gz > $d/off.out 2> $d/off.err; off=$?
  build/native/cpp/pkc_report $d/on.json.gz --output $d/on.report.json
  build/native/cpp/pkc_report $d/off.json.gz --output $d/off.report.json
  diff=$(python3 ${0:a:h}/compare.py $d/on.report.json $d/off.report.json | head -1)
  python3 -B -m tools.profiling.records $d/records.jsonl $d/on.json.gz > $d/check.txt; check=$?
  echo "$name: exit on $on off $off; on vs off: $diff; checker exit $check, $(grep -c ': ok$' $d/check.txt)/$(wc -l < $d/check.txt | tr -d ' ') frames ok; $(wc -l < $d/records.jsonl | tr -d ' ') events"
done
