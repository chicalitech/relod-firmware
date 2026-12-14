"""Bound the VL53L5CX ULD wait loops that can spin forever.

ST's _vl53l5cx_poll_for_answer() notes a 2 s timeout but keeps looping, and the
MCU-stop poll in vl53l5cx_stop_ranging() does the same after 5 s. A sensor that
stops answering would hold the board awake until the battery runs out. This
patches the pinned SparkFun copy in .pio/libdeps before each build so both loops
exit with an error status; the firmware then sleeps the imager and retries on a
later wake. The build fails if the upstream code no longer matches, so a library
bump can't silently drop the fix.
"""
from pathlib import Path

Import("env")

MARKER = "/* relod: bounded wait */"
PATCHES = [
    (  # _vl53l5cx_poll_for_answer: stop after the 2 s it already counts.
        "\t\tif (timeout >= (uint8_t)200) /* 2s timeout */\n"
        "\t\t{\n"
        "\t\t\tstatus |= p_dev->temp_buffer[2];\n"
        "\t\t}\n",
        "\t\tif (timeout >= (uint8_t)200) /* 2s timeout */\n"
        "\t\t{\n"
        "\t\t\tstatus |= p_dev->temp_buffer[2];\n"
        f"\t\t\tstatus |= VL53L5CX_STATUS_ERROR; break; {MARKER}\n"
        "\t\t}\n",
    ),
    (  # vl53l5cx_stop_ranging: MCU-stop poll.
        "\t\t\tif (timeout > (uint16_t)500)\n"
        "\t\t\t{\n"
        "\t\t\t\tstatus = VL53L5CX_STATUS_ERROR;\n"
        "\t\t\t}\n",
        "\t\t\tif (timeout > (uint16_t)500)\n"
        "\t\t\t{\n"
        "\t\t\t\tstatus = VL53L5CX_STATUS_ERROR;\n"
        f"\t\t\t\tbreak; {MARKER}\n"
        "\t\t\t}\n",
    ),
]

source = (Path(env.subst("$PROJECT_LIBDEPS_DIR")) / env.subst("$PIOENV") /
          "SparkFun VL53L5CX Arduino Library" / "src" / "vl53l5cx_api.cpp")
if not source.exists():
    raise RuntimeError(f"VL53L5CX library not installed at {source}")
text = source.read_text()
if text.count(MARKER) != len(PATCHES):
    for old, new in PATCHES:
        if text.count(old) != 1:
            raise RuntimeError("VL53L5CX ULD changed; review patch_vl53l5cx.py")
        text = text.replace(old, new)
    source.write_text(text)
    print("Patched VL53L5CX ULD wait loops with timeouts")
