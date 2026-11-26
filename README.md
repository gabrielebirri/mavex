# Mavex

A (really) tiny linear algebra library for space applications, written in C++17. 

Header-only, with fixed-size matrices stored on the stack: no heap allocation, no exceptions, and dimension mismatches caught at compile time

## Features

- `mavex::Matrix<T, R, C>`: fixed-size, column-major matrix (`Vector` is just a matrix with one column)
- Matrix multiplication, matrix-vector multiplication, Euclidean norm
- Rotation matrices about the X, Y and Z axes
- `disp` helper to print a matrix to the shell

## Layout

```
mavex/
  CMakeLists.txt
  include/mavex/
    core.hpp         # Matrix type and basic operations
    rotations.hpp    # rotX, rotY, rotZ
  debug/             # small test programs
```

## Usage

```cpp
#include <mavex/core.hpp>
#include <mavex/rotations.hpp>

int main() {
  mavex::Matrix<float, 3, 1> v;
  v(0, 0) = 1.0f;

  mavex::Matrix<float, 3, 3> R = mavex::rotZ(1.5707963f);  // 90 deg, radians
  auto w = mavex::matrixMult(R, v);                        // ~ (0, 1, 0)

  mavex::disp(w);
}
```

## Build

```bash
mkdir build && cd build
cmake ..
make
```

To use it from another CMake project, link against the `mavex` target:

```cmake
target_link_libraries(my_program PRIVATE mavex)
```

## Conventions

- Matrices are column-major, accessed as `A(row, col)`.
- Angles are in radians.
- Rotation matrices are active (they rotate the vector, not the frame).
- All types in a single operation must match (e.g. all `float`).

## Status

NOTE: this is a personal project to learn C++ and use the library for other personal projects. Not flight-qualified.