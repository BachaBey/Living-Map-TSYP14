# PlatformIO pre-build script: build the sketch in Firmware/<custom_sketch>/ for each environment.
Import("env")

sketch = env.GetProjectOption("custom_sketch", env["PIOENV"])
env.Replace(PROJECT_SRC_DIR="$PROJECT_DIR/Firmware/" + sketch)
