"""Прогон официальных riscv-tests (rv32ui + rv32um) на ядре.
Запуск: python run_tests.py [core_top.sv ...]   (по умолчанию rtl/core_pipe.sv)
"""
import os, subprocess, sys, glob, struct, re

ROOT = os.path.dirname(os.path.abspath(__file__))
TOOLS = r"C:\Users\Admin\tools"
VL_ROOT = os.path.join(TOOLS, r"osscad\oss-cad-suite\share\verilator")
os.environ["VERILATOR_ROOT"] = VL_ROOT.replace("\\", "/")
os.environ["PYTHON3"] = sys.executable.replace("\\", "/")  # python3 в PATH — заглушка Microsoft Store
os.environ["PATH"] = os.pathsep.join([
    os.path.join(TOOLS, "shims"),
    os.path.join(TOOLS, r"mingw\mingw64\bin"),
    os.path.join(TOOLS, r"osscad\oss-cad-suite\bin"),
    os.path.join(TOOLS, r"osscad\oss-cad-suite\lib"),
    os.path.join(TOOLS, r"xpack\xpack-riscv-none-elf-gcc-15.2.0-1\bin"),
    os.environ["PATH"]])
ISA = os.path.join(ROOT, "third_party", "riscv-tests-isa")
BUILD = os.path.join(ROOT, "build")
SKIP = {"dirty",     # нужен MMU (биты A/D) — следующий шаг
        "ma_data",   # невыровненный доступ — не поддерживаем (по спецификации допустимо ловушкой)
        "pmpaddr"}   # PMP нет (0 областей — допустимо), тест требует хотя бы одну

def sh(cmd):
    return subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")

def to_hex(binf, hexf):
    data = open(binf, "rb").read()
    data += b"\0" * (-len(data) % 4)
    with open(hexf, "w") as f:
        for i in range(0, len(data), 4):
            f.write("%08x\n" % struct.unpack_from("<I", data, i)[0])

def build_prog(src, name, extra=(), env="env"):
    elf = os.path.join(BUILD, name + ".elf")
    r = sh(["riscv-none-elf-gcc", "-march=rv32ima_zicsr_zifencei", "-mabi=ilp32", "-static",
            "-nostdlib", "-nostartfiles", "-T", os.path.join(ROOT, "env", "link.ld"),
            "-I", os.path.join(ROOT, env), "-I", os.path.join(ISA, "macros", "scalar"),
            *extra, src, "-o", elf])
    if r.returncode:
        raise RuntimeError(r.stderr[-2000:])
    binf = elf[:-4] + ".bin"
    sh(["riscv-none-elf-objcopy", "-O", "binary", elf, binf])
    hexf = elf[:-4] + ".hex"
    to_hex(binf, hexf)
    return hexf

def defs_for(rtl):
    return (["-DOOO"] if any("ooo" in os.path.basename(f) for f in rtl) else []) + (["-DW4"] if any("ooo4" in os.path.basename(f) for f in rtl) else [])

def build_vl(rtl, defs):
    """Verilator: в 50-100 раз быстрее Icarus. Пересобирает, только если исходники новее."""
    tag = "_".join([os.path.basename(f)[:-3] for f in rtl] + [d[2:].lower() for d in defs])
    mdir = os.path.join(BUILD, "vl", tag)
    exe = os.path.join(mdir, "Vsim.exe")
    srcs = [os.path.join(ROOT, "tb", "tb.sv"), os.path.join(ROOT, "rtl", "cache.sv"), os.path.join(ROOT, "rtl", "div_iter.sv"), *rtl]
    if os.path.exists(exe) and os.path.getmtime(exe) > max(os.path.getmtime(f) for f in srcs):
        return exe
    r = sh(["verilator_bin", "--cc", "--exe", "--main", "--timing", "-Wno-fatal", "-Wno-lint", "-Wno-style",
            *defs, "--top-module", "tb", "-Mdir", mdir, "-o", "Vsim", *srcs])
    if r.returncode:
        raise RuntimeError(r.stderr[-3000:])
    r = sh(["make", "-j2", "-C", mdir, "-f", "Vtb.mk", "OPT_GLOBAL=-O2", "OPT_FAST=-O2", "OPT_SLOW=-O1", "PYTHON3=" + os.environ["PYTHON3"], "Vsim"])
    if r.returncode:
        raise RuntimeError((r.stdout + r.stderr)[-3000:])
    # промежуточные файлы компилятора — ~300 МБ на сборку, а на диске C мало места
    for pat in ("*.o", "*.gch", "*.a", "*.d"):
        for f in glob.glob(os.path.join(mdir, pat)):
            os.remove(f)
    return exe

def run_sim(sim, hexf, maxc):
    """sim — путь к .vvp (Icarus) или .exe (Verilator)."""
    args = ["+hex=" + hexf.replace("\\", "/"), "+max=%d" % maxc]
    cmd = [sim, *args] if sim.endswith(".exe") else ["vvp", "-n", sim, *args]
    return subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")

def build_sim(rtl):
    if os.environ.get("SIM", "vl") == "vl":
        defs = (["-DOOO"] if any("ooo" in os.path.basename(f) for f in rtl) else []) + (["-DW4"] if any("ooo4" in os.path.basename(f) for f in rtl) else [])
        defs += [a for a in os.environ.get("SIMDEFS", "").split() if a]
        return build_vl(rtl, defs)
    defs = (["-DOOO"] if any("ooo" in os.path.basename(f) for f in rtl) else []) + (["-DW4"] if any("ooo4" in os.path.basename(f) for f in rtl) else [])
    defs += [a for a in os.environ.get("SIMDEFS", "").split() if a]
    tag = "_".join([os.path.basename(f)[:-3] for f in rtl] + [d[2:].lower() for d in defs])
    out = os.path.join(BUILD, "sim_" + tag + "_" + str(os.getpid()) + ".vvp")
    r = sh(["iverilog", "-g2012", *defs, "-o", out, os.path.join(ROOT, "tb", "tb.sv"), os.path.join(ROOT, "rtl", "cache.sv"), os.path.join(ROOT, "rtl", "div_iter.sv"), *rtl])
    errs = [l for l in r.stderr.splitlines() if "sorry: constant selects" not in l]
    if r.returncode:
        raise RuntimeError("\n".join(errs))
    return out

def main():
    os.makedirs(BUILD, exist_ok=True)
    rtl = sys.argv[1:] or [os.path.join(ROOT, "rtl", "core_pipe.sv")]
    sim = build_sim(rtl)
    tests = sorted(glob.glob(os.path.join(ISA, "rv32ui", "*.S"))) + sorted(glob.glob(os.path.join(ISA, "rv32um", "*.S"))) + \
        (sorted(glob.glob(os.path.join(ISA, "rv32ua", "*.S"))) if "-DOOO" in defs_for(rtl) else []) + \
        (sorted(glob.glob(os.path.join(ISA, "rv32mi", "*.S")) + glob.glob(os.path.join(ISA, "rv32si", "*.S"))) if "-DW4" in defs_for(rtl) else [])
    ok = bad = 0
    for t in tests:
        name = os.path.basename(os.path.dirname(t)) + "-" + os.path.basename(t)[:-2]
        if os.path.basename(t)[:-2] in SKIP:
            continue
        try:
            hexf = build_prog(t, name, env=os.path.join("env", "mi") if ("rv32mi" in t or "rv32si" in t) else "env")
        except RuntimeError as e:
            print(f"{name:22} BUILD ERROR\n{e}"); bad += 1; continue
        r = run_sim(sim, hexf, 200000)
        line = next((l for l in r.stdout.splitlines() if re.match(r"(PASS|FAIL|TIMEOUT)", l)), r.stdout.strip()[-200:])
        good = line.startswith("PASS")
        ok += good; bad += not good
        print(f"{name:22} {line}")
    print(f"\nИтого: {ok} прошло, {bad} упало")
    sys.exit(1 if bad else 0)

if __name__ == "__main__":
    main()
