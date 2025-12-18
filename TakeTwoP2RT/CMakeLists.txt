cmake_minimum_required(VERSION 3.10)
project(TakeTwoP2RT C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra -O2")

# Use pkg-config to find SDL2 and SDL2_ttf
find_package(PkgConfig REQUIRED)
pkg_check_modules(SDL2 REQUIRED sdl2)
pkg_check_modules(SDL2_TTF REQUIRED SDL2_ttf)

# Include directories
include_directories(include)
include_directories(${SDL2_INCLUDE_DIRS})
include_directories(${SDL2_TTF_INCLUDE_DIRS})

# Source files
set(SOURCES
    src/main.c
    src/building.c
    src/visualization.c
    src/input.c
    src/robot.c
    src/planner.c
    src/simulation.c
    src/output.c
    src/grid_printer.c
    src/process_pool.c
)

# Create executable
add_executable(p2rt ${SOURCES})

# Link libraries with pkg-config
target_link_libraries(p2rt ${SDL2_LIBRARIES} ${SDL2_TTF_LIBRARIES} m)

# Also include linking flags from pkg-config
target_compile_options(p2rt PUBLIC ${SDL2_CFLAGS} ${SDL2_TTF_CFLAGS})
target_link_options(p2rt PUBLIC ${SDL2_LDFLAGS} ${SDL2_TTF_LDFLAGS})

# Output directory
set_target_properties(p2rt PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)
