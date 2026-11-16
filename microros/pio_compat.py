"""Adapt upstream's flag join to SCons/Arduino 3.x nested flag groups.

Applied only before this environment executes micro_ros_platformio's builder.
No dependency files or web environment flags are modified.
"""
Import("env")


def flatten(values):
    for value in values:
        if isinstance(value, (list, tuple)):
            yield from flatten(value)
        else:
            yield str(value)


original_sconscript = env.SConscript


def compatible_sconscript(environment, *args, **kwargs):
    if args and "micro_ros_platformio" in str(args[0]) and str(args[0]).endswith("extra_script.py"):
        library_env = kwargs.get("exports", {}).get("env")
        if library_env is not None:
            for key in ("CFLAGS", "CXXFLAGS", "CCFLAGS"):
                library_env[key] = list(flatten(library_env.get(key, [])))
            # Arduino 3.x newlib includes sys/reent.h -> sdkconfig.h. Upstream
            # passes compiler flags to CMake but omits the SDK CPPPATH entries.
            for path in library_env.get("CPPPATH", []):
                include = "-I" + library_env.subst(str(path))
                if include not in library_env["CCFLAGS"]:
                    library_env["CCFLAGS"].append(include)
            library_env["CCFLAGS"] += ["-include", library_env.subst("$PROJECT_DIR/microros/ros_asserts.h")]
    return original_sconscript(*args, **kwargs)


env.AddMethod(compatible_sconscript, "SConscript")
