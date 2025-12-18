# TakeTwoP2RT - Rescue Robot 3D Building Explorer

A complete functional C program that generates 3D collapsed buildings with survivors and provides interactive visualization using SDL2.

## Building & Running

### Prerequisites
- Linux with GCC compiler
- CMake (version 3.10+)
- SDL2 development libraries

### Build Instructions

```bash
cd /home/kareem/TakeTwoP2RT
mkdir -p build
cd build
cmake ..
make
```

The executable will be created at `bin/p2rt`

### Running the Program

```bash
cd /home/kareem/TakeTwoP2RT/build
./bin/p2rt
```

## Usage

When the program starts, it will prompt you for:

1. **Width (X dimension)**: 5-100 cells
2. **Depth (Y dimension)**: 5-100 cells  
3. **Height (# of floors)**: 2-20 floors
4. **Obstacle Ratio %**: 10-80% of cells as obstacles
5. **Number of Survivors**: 1-100 survivors

After entering parameters, the building is generated and the 3D visualizer opens.

## Features

### Building Generation
- **3D Grid**: X, Y (horizontal), Z (floor level/height)
- **Random Obstacles**: User-specified percentage of blocked cells
- **Entry Points**: Randomly placed on edges of each floor (especially highest floor)
- **Holes/Passages**: Random connections between floors (non-obstacle cells only)
- **Survivors**: Randomly distributed on non-obstacle cells
- **No Negative Coords**: All coordinates are non-negative integers

### Visualization

**Main View (Left Panel):**
- 3D layered representation of all floors
- Lower floors appear dimmed in the background
- Current floor is highlighted

**Information Panel (Right Panel):**
- Color legend showing all cell types
- Current floor information
- Control instructions

### Interactive Controls

| Key | Action |
|-----|--------|
| UP Arrow | Navigate to higher floor |
| DOWN Arrow | Navigate to lower floor |
| Q / E | Rotate around Y-axis |
| W / S | Rotate around X-axis |
| A / D | Zoom in/out |
| ESC or Close | Exit program |

## Cell Types & Colors

- **Light Gray**: Empty/non-obstacle (walkable)
- **Dark Gray**: Obstacle/wall (blocked)
- **Green**: Entry point (edge cell for floor entry)
- **Orange**: Hole/passage (connection to lower floor)
- **Red**: Survivor location

## Project Structure

```
TakeTwoP2RT/
├── include/
│   ├── building.h      # Building data structures
│   ├── visualization.h # SDL2 visualization
│   ├── input.h         # User input handling
│   └── math3d.h        # 3D math utilities
├── src/
│   ├── main.c          # Main entry point
│   ├── building.c      # Building generation logic
│   ├── visualization.c # SDL2 rendering
│   ├── input.c         # Input processing
│   └── math3d.c        # 3D transformations
├── CMakeLists.txt      # Build configuration
└── build/              # Build directory

## Key Implementation Details

### Building Data Structure
- 3D grid `[z][y][x]` for efficient floor-based access
- Automatic entry point generation on edges
- Random but valid placement of survivors and holes
- Ensures at least one entry point per floor

### Rendering
- Isometric-style 3D visualization
- Floor-by-floor navigation
- Real-time input handling
- 60 FPS rendering with VSync

### Memory Management
- All dynamic allocations properly freed
- No memory leaks
- Safe error handling throughout

## Future Enhancements

When robot specifications are ready:
- Pathfinding algorithms (A*, Genetic Algorithm)
- Sensor simulation (heat, CO2)
- Robot movement animation
- Mission planning visualization
