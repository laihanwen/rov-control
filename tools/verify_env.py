"""End-to-end verification for the Plan A (CMake + Ninja + Arm GCC + ccache + Host GCC + Python) environment."""

from pathlib import Path
import os
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
TOOLCHAIN_FILE = ROOT / "cmake" / "toolchains" / "arm-none-eabi-gcc.cmake"


def run_cmd(cmd, cwd=None, env=None, capture=True):
    return subprocess.run(
        cmd,
        cwd=str(cwd) if cwd else None,
        env=env,
        text=True,
        capture_output=capture,
        check=True,
    )


def first_line(text):
    for line in text.splitlines():
        line = line.strip()
        if line:
            return line
    return ""


def check_tools():
    print("[1/5] Checking required CLI tools...")
    tools = [
        ("arm-none-eabi-gcc", ["--version"]),
        ("arm-none-eabi-objcopy", ["--version"]),
        ("arm-none-eabi-size", ["--version"]),
        ("cmake", ["--version"]),
        ("ninja", ["--version"]),
        ("gcc", ["--version"]),
        ("ccache", ["--version"]),
    ]
    missing = []
    for name, args in tools:
        path = shutil.which(name)
        if not path:
            print(f"  MISSING: {name}")
            missing.append(name)
            continue
        res = run_cmd([path, *args])
        print(f"  OK {name}: {first_line(res.stdout)} ({path})")
    print(f"  OK python: {sys.version.split()[0]} ({sys.executable})")
    if missing:
        raise RuntimeError(f"Missing required tools: {', '.join(missing)}")


def check_ccache_config():
    print("[2/5] Checking ccache E-drive cache configuration...")
    res = run_cmd(["ccache", "-p"])
    cache_dir = None
    temp_dir = None
    for line in res.stdout.splitlines():
        m_cache = re.search(r"\bcache_dir\s*=\s*(.+)$", line)
        if m_cache:
            cache_dir = m_cache.group(1).strip()
        m_temp = re.search(r"\btemporary_dir\s*=\s*(.+)$", line)
        if m_temp:
            temp_dir = m_temp.group(1).strip()
    print(f"  cache_dir     = {cache_dir}")
    print(f"  temporary_dir = {temp_dir}")
    if not cache_dir or not cache_dir.upper().startswith("E:"):
        raise RuntimeError(f"Expected ccache cache_dir on E:, got: {cache_dir!r}")
    if not temp_dir or not temp_dir.upper().startswith("E:"):
        raise RuntimeError(f"Expected ccache temporary_dir on E:, got: {temp_dir!r}")
    print("  OK ccache cache and temp directories are on E:")


def smoke_temp_root():
    env_tmp = os.environ.get("ROV_TMP_DIR") or os.environ.get("TEMP") or tempfile.gettempdir()
    p = Path(env_tmp)
    p.mkdir(parents=True, exist_ok=True)
    return p


def test_arm_cross_compile():
    print("[3/5] Running STM32 Cortex-M4F CMake + Ninja + ccache cross-compile smoke test...")
    if not TOOLCHAIN_FILE.is_file():
        raise RuntimeError(f"Toolchain file not found: {TOOLCHAIN_FILE}")
    base = smoke_temp_root()
    with tempfile.TemporaryDirectory(prefix="verify-arm-", dir=str(base)) as tmp:
        src = Path(tmp) / "src"
        bld = Path(tmp) / "bld"
        src.mkdir()
        (src / "CMakeLists.txt").write_text(
            "cmake_minimum_required(VERSION 3.25)\n"
            "project(rov_arm_smoke C)\n"
            "add_executable(smoke main.c)\n"
            "target_link_options(smoke PRIVATE --specs=nosys.specs)\n"
            "target_link_libraries(smoke PRIVATE m)\n",
            encoding="utf-8",
        )
        (src / "main.c").write_text(
            "#include <math.h>\n"
            "volatile float out_val;\n"
            "int main(void) {\n"
            "    float x = 0.5f;\n"
            "    out_val = sinf(x) + sqrtf(2.0f);\n"
            "    return 0;\n"
            "}\n",
            encoding="utf-8",
        )
        run_cmd([
            "cmake", "-S", str(src), "-B", str(bld), "-G", "Ninja",
            f"-DCMAKE_TOOLCHAIN_FILE={TOOLCHAIN_FILE}",
            "-DCMAKE_BUILD_TYPE=Debug",
            "-DCMAKE_C_COMPILER_LAUNCHER=ccache",
        ])
        run_cmd(["cmake", "--build", str(bld)])
        elf = bld / "smoke.elf"
        hex_file = bld / "smoke.hex"
        if not elf.is_file():
            raise RuntimeError(f"Expected ELF not generated: {elf}")
        size_res = run_cmd(["arm-none-eabi-size", str(elf)])
        run_cmd(["arm-none-eabi-objcopy", "-O", "ihex", str(elf), str(hex_file)])
        if not hex_file.is_file() or hex_file.stat().st_size == 0:
            raise RuntimeError(f"Expected HEX not generated: {hex_file}")
        for line in size_res.stdout.splitlines():
            print(f"  {line}")
        print(f"  OK generated smoke.elf ({elf.stat().st_size} B) and smoke.hex ({hex_file.stat().st_size} B)")


def test_host_compile():
    print("[4/5] Running Host C (CMake + Ninja + gcc + ccache) smoke test...")
    base = smoke_temp_root()
    with tempfile.TemporaryDirectory(prefix="verify-host-", dir=str(base)) as tmp:
        src = Path(tmp) / "src"
        bld = Path(tmp) / "bld"
        src.mkdir()
        (src / "CMakeLists.txt").write_text(
            "cmake_minimum_required(VERSION 3.25)\n"
            "project(rov_host_smoke C)\n"
            "add_executable(host_smoke main.c)\n",
            encoding="utf-8",
        )
        (src / "main.c").write_text(
            "#include <stdio.h>\n"
            "int main(void) {\n"
            "    puts(\"ROV_HOST_SMOKE_OK\");\n"
            "    return 0;\n"
            "}\n",
            encoding="utf-8",
        )
        run_cmd([
            "cmake", "-S", str(src), "-B", str(bld), "-G", "Ninja",
            "-DCMAKE_C_COMPILER=gcc",
            "-DCMAKE_BUILD_TYPE=Debug",
            "-DCMAKE_C_COMPILER_LAUNCHER=ccache",
        ])
        run_cmd(["cmake", "--build", str(bld)])
        exe = bld / ("host_smoke.exe" if os.name == "nt" else "host_smoke")
        res = run_cmd([str(exe)])
        if res.stdout.strip() != "ROV_HOST_SMOKE_OK":
            raise RuntimeError(f"Unexpected host smoke output: {res.stdout!r}")
        print("  OK host_smoke.exe built and printed ROV_HOST_SMOKE_OK")


def check_python_env():
    print("[5/5] Checking Python dependencies and E-drive cache env vars...")
    import serial  # noqa: F401
    import pytest  # noqa: F401
    print(f"  OK pyserial {serial.__version__}")
    print(f"  OK pytest   {pytest.__version__}")
    for key in ("PIP_CACHE_DIR", "PYTHONPYCACHEPREFIX"):
        val = os.environ.get(key, "")
        print(f"  {key} = {val}")
        if not val.upper().startswith("E:"):
            raise RuntimeError(f"Expected {key} on E:, got: {val!r}")
    print("  OK Python cache env vars point to E:")


def main():
    check_tools()
    check_ccache_config()
    test_arm_cross_compile()
    test_host_compile()
    check_python_env()
    print("\nALL ENVIRONMENT CHECKS PASSED.")


if __name__ == "__main__":
    main()
