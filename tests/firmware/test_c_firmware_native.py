"""Yerel GCC C99 (-Werror -Wdouble-promotion) ile gercek ESP32 ortak C modullerini test eder."""

from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[2]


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
        str(ROOT / "tests" / "firmware" / "c_test_runner.c"),
        str(ROOT / "esp32" / "common" / "kalman_imu.c"),
        str(ROOT / "esp32" / "common" / "ultrasonic_filter.c"),
        str(ROOT / "esp32" / "common" / "wheel_odometry.c"),
        str(ROOT / "esp32" / "common" / "drive_control.c"),
        str(ROOT / "esp32" / "common" / "oled_ssd1306.c"),
    ]

    compile_cmd = [
        gcc,
        "-std=c99",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-Wdouble-promotion",
        "-I",
        str(ROOT / "esp32" / "common"),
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


def test_each_arduino_sketch_common_links_standalone(tmp_path: Path) -> None:
    gcc = _find_gcc()
    stub = tmp_path / "link_check_main.c"
    stub.write_text(
        """
#include "drive_control.h"
int main(void)
{
    VehicleFSM_t fsm;
    WheelOdometry_t odom;
    VehicleCommandOutput_t out;
    GloveButtonManager_t btn;
    WheelOdometry_Init(&odom);
    VehicleFSM_Init(&fsm, 0U);
    VehicleFSM_Update(&fsm, 10U, 0.01f, 100.0f, 0.0f, 100.0f, 0.0f, &odom, true, &out);
    GloveButtonManager_Init(&btn);
    GloveButtonManager_Update(&btn, 10U, false, false, false);
    return 0;
}
""".lstrip(),
        encoding="utf-8",
    )

    for sketch_name in ("vehicle_esp32", "glove_esp32", "bench_test_esp32"):
        common_dir = ROOT / "esp32" / sketch_name / "src" / "common"
        c_sources = sorted(str(p) for p in common_dir.glob("*.c"))
        assert len(c_sources) > 0, f"{sketch_name}/src/common icinde .c dosyasi yok"
        exe_path = tmp_path / f"{sketch_name}_link_check.exe"
        cmd = [
            gcc,
            "-std=c99",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wdouble-promotion",
            "-I",
            str(common_dir),
            str(stub),
            *c_sources,
            "-lm",
            "-o",
            str(exe_path),
        ]
        comp = subprocess.run(cmd, capture_output=True, text=True, check=False)
        assert comp.returncode == 0, f"{sketch_name} baglanti/derleme hatasi:\n{comp.stderr}"

