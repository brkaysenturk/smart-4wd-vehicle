from pathlib import Path

Import("env")  # noqa: F821

sketch_dir = env.GetProjectOption("custom_sketch_dir")
if sketch_dir:
    env.Replace(PROJECT_SRC_DIR=str(Path(env["PROJECT_DIR"]) / sketch_dir))
