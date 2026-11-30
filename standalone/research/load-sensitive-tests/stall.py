# stall.py BINARY FILTER LOG
# Runs the gtest FILTER of BINARY and, while it runs, pauses it and its child processes (its IPOPT workers) for STALL
# seconds (default 1.5) after every RUN seconds (default 0.2) of running: a machine stall longer than a wall budget.
import os
import re
import signal
import subprocess
import sys
import time

binary, test_filter, log = sys.argv[1:4]
with open(log, "w") as out:
    proc = subprocess.Popen([binary, f"--gtest_filter={test_filter}"], stdout=out, stderr=subprocess.STDOUT)
    stalls = 0
    while proc.poll() is None:
        time.sleep(float(os.environ.get("RUN", "0.2")))
        children = subprocess.run(["pgrep", "-P", str(proc.pid)], capture_output=True, text=True).stdout.split()
        group = [proc.pid] + [int(c) for c in children]
        for pid in group:
            try:
                os.kill(pid, signal.SIGSTOP)
            except ProcessLookupError:
                pass
        time.sleep(float(os.environ.get("STALL", "1.5")))
        for pid in group:
            try:
                os.kill(pid, signal.SIGCONT)
            except ProcessLookupError:
                pass
        stalls += 1
    code = proc.wait()
verdict = re.findall(r"^\[  (?:PASSED|FAILED)  \].*", open(log).read(), re.M)
print(f"exit {code} stalls {stalls} {' | '.join(verdict)}")
