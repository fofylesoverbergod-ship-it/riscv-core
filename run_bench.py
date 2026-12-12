"""Прогон программы (по умолчанию CoreMark) на ядре в симуляторе.
python run_bench.py pipe|ooo [hex]
"""
import os, subprocess, sys, time
import run_tests as rt

core = sys.argv[1] if len(sys.argv) > 1 else "ooo"
hexf = sys.argv[2] if len(sys.argv) > 2 else os.path.join(rt.BUILD, "coremark.hex")
rtl = [os.path.join(rt.ROOT, "rtl", f"core_{core}.sv")]
os.makedirs(rt.BUILD, exist_ok=True)
sim = rt.build_sim(rtl)
t = time.time()
r = rt.run_sim(sim, hexf, 50000000)
print(r.stdout)
print(f"[{core}] симуляция заняла {time.time()-t:.0f} с")
