#include <iostream>
#include <mavex/core.hpp>
#include <mavex/rotations.hpp>

int main() {
  // a vector pointing along X
  mavex::Matrix<float, 3, 1> v;
  v(0, 0) = 1.0f;   // (1, 0, 0)

  // rotation of 90 degrees about Z (angle in radians)
  mavex::Matrix<float, 3, 3> R = mavex::rotZ(1.5707963f);

  // rotated vector = R * v
  mavex::Matrix<float, 3, 1> w = mavex::matrixMult(R, v);

  std::cout << "rotated vector:\n";
  for (std::size_t i = 0; i < 3; ++i) {
    std::cout << w(i, 0) << '\n';
  }
}