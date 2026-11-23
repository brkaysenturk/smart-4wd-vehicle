"""Yerel GCC C99 (-Werror -Wdouble-promotion) ile gercek STM32 ortak C modullerini test eder."""

from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def _find_gcc() -> str:
    candidates = [
        shutil.which("gcc"),
        r"C:\msys64\ucrt64\bin\gcc.exe",
        r"C:\MinGW\bin\gcc.exe",
    ]
    for c in candidates:
        if c and Path(c).exists():
            return str(c)
    raise AssertionError("GCC derleyicisi bulunamadi.")


def test_c_firmware_compiles_without_double_promotion_and_passes(tmp_path: Path) -> None:
    gcc = _find_gcc()
    exe_path = tmp_path / "c_test_runner.exe"

    sources = [
        str(ROOT / "tests" / "c_test_runner.c"),
        str(ROOT / "firmware" / "common" / "kalman_imu.c"),
        str(ROOT / "firmware" / "common" / "ultrasonic_filter.c"),
        str(ROOT / "firmware" / "common" / "wheel_odometry.c"),
        str(ROOT / "firmware" / "common" / "drive_control.c"),
        str(ROOT / "firmware" / "vehicle" / "Core" / "Src" / "oled_ssd1306.c"),
    ]

    compile_cmd = [
        gcc,
        "-std=c99",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-Wdouble-promotion",
        "-I",
        str(ROOT / "firmware" / "common"),
        "-I",
        str(ROOT / "firmware" / "vehicle" / "Core" / "Inc"),
        *sources,
        "-lm",
        "-o",
        str(exe_path),
    ]

    comp = subprocess.run(compile_cmd, capture_output=True, text=True, check=False)
    assert comp.returncode == 0, f"GCC derleme hatasi:\n{comp.stderr}"

    run = subprocess.run([str(exe_path)], capture_output=True, text=True, check=False)
    assert run.returncode == 0, f"C test calistirma hatasi:\n{run.stderr}\n{run.stdout}"
    assert "ALL_C_FIRMWARE_TESTS_PASSED" in run.stdout
