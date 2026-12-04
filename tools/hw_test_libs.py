from pathlib import Path

Import("env")

project_dir = Path(env.subst("$PROJECT_DIR")).resolve()
root_lib_dir = (project_dir / "lib").resolve()
hw_test_lib_dir = str((project_dir / "src" / "HW_Test" / "lib").resolve())

# HW_Test carries its own vendored libraries under src/HW_Test/lib; replace the
# root lib/ entry so PlatformIO's LDF resolves HW_Test's APIs instead of EFB's.
env["LIBSOURCE_DIRS"] = [
    hw_test_lib_dir if Path(env.subst(d)).resolve() == root_lib_dir else d
    for d in env.get("LIBSOURCE_DIRS", [])
]
