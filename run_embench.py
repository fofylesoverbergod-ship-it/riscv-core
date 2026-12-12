"""Embench-IoT на ядре в симуляторе (укороченный прогон).
python run_embench.py [ooo4|pipe] [делитель повторов, по умолчанию 8] [имена программ...]

Число повторов каждой программы (LOCAL_SCALE_FACTOR) делится на заданный делитель,
а такты пересчитываются на одну итерацию. Эталон Embench — Arm Cortex-M4 (STM32F4, 16 МГц), снят с gsf=16, то есть 16*LOCAL_SCALE_FACTOR итераций:
ref_cycles_на_итерацию = время_мс * 16000 / (16 * LOCAL_SCALE_FACTOR). Оценка на МГц = ref_cycles_на_итерацию / наши_такты_на_итерацию,
итог — среднее геометрическое. Это НЕ официальный прогон Embench (тот требует полного числа повторов).
"""
import glob, json, math, os, re, shutil, struct, sys
import run_tests as rt

core = sys.argv[1] if len(sys.argv) > 1 else "ooo4"
DIV = int(sys.argv[2]) if len(sys.argv) > 2 else 8
only = set(sys.argv[3:])
E = os.path.join(rt.ROOT, "third_party", "embench")
SW = os.path.join(rt.ROOT, "sw", "embench")
OUT = os.path.join(rt.BUILD, "embench")
os.makedirs(OUT, exist_ok=True)
ref = json.load(open(os.path.join(E, "baseline-data", "speed.json")))
sim = rt.build_sim([os.path.join(rt.ROOT, "rtl", f"core_{core}.sv")])

res = {}
for b in sorted(ref):
    if only and b not in only:
        continue
    src = os.path.join(E, "src", b)
    wd = os.path.join(OUT, b)
    shutil.rmtree(wd, ignore_errors=True)
    shutil.copytree(src, wd)
    lsf = None
    for f in glob.glob(os.path.join(wd, "*.c")):
        s = open(f, encoding="utf-8", errors="replace").read()
        m = re.search(r"#define\s+LOCAL_SCALE_FACTOR\s+(\d+)", s)
        if m:
            lsf = int(m.group(1))
            new = max(1, round(lsf / DIV))
            s = s.replace(m.group(0), f"#define LOCAL_SCALE_FACTOR {new}")
            open(f, "w", encoding="utf-8").write(s)
            lsf_run = new
    if lsf is None:
        print(f"{b}: не найден LOCAL_SCALE_FACTOR"); continue
    elf = os.path.join(wd, "b.elf")
    r = rt.sh(["riscv-none-elf-gcc", "-O2", "-std=gnu17", "-march=rv32im", "-mabi=ilp32", "-static", "-nostartfiles",
               "-Wl,--no-relax", "-T", os.path.join(SW, "link.ld"),
               "-I", os.path.join(E, "support"), "-I", SW, "-DHAVE_BOARDSUPPORT_H",
               "-DWARMUP_HEAT=1", "-DGLOBAL_SCALE_FACTOR=1",
               os.path.join(SW, "crt0.S"), os.path.join(SW, "boardsupport.c"),
               os.path.join(E, "support", "main.c"), os.path.join(E, "support", "beebsc.c"),
               *glob.glob(os.path.join(wd, "*.c")), "-lm", "-lc", "-lgcc", "-o", elf])
    if r.returncode:
        print(f"{b}: ошибка сборки\n{r.stderr[-1500:]}"); continue
    binf = elf[:-4] + ".bin"; hexf = elf[:-4] + ".hex"
    rt.sh(["riscv-none-elf-objcopy", "-O", "binary", elf, binf])
    rt.to_hex(binf, hexf)
    out = rt.run_sim(sim, hexf, 400000000).stdout
    m = re.search(r"CYCLES (\d+)", out)
    ok = "PASS" in out
    if not m or not ok:
        print(f"{b}: {'ПРОВЕРКА НЕ ПРОШЛА' if m else 'нет результата'} | {out.strip()[-300:]}"); continue
    cyc = int(m.group(1))
    per_it = cyc / lsf_run
    ref_it = ref[b] * 16000 / (16 * lsf)
    res[b] = ref_it / per_it
    print(f"{b:16s} повторов {lsf_run:4d}/{lsf:<5d} тактов {cyc:10d}  к Cortex-M4 на МГц: {res[b]:.2f}", flush=True)

if res:
    g = math.exp(sum(math.log(v) for v in res.values()) / len(res))
    print(f"\nEmbench (укороченный, {len(res)} программ): {g:.2f} × Cortex-M4 на МГц")
