Import("env")

# BuildSources handles an external unit outside PlatformIO's normal project
# source builder, so explicitly supply the project's public header directory.
env.AppendUnique(CPPPATH=[env.subst("$PROJECT_DIR/include")])

# Include exactly this external translation unit, not firmware main.cpp or host tests.
env.BuildSources(
    "$BUILD_DIR/hardware_tests", "$PROJECT_DIR/hardware_tests",
    src_filter="-<*> +<motor_sequence.cpp>",
)
