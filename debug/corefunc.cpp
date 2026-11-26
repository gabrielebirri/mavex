#include <iostream>
#include <mavex/core.hpp>

int main() {
  constexpr std::size_t n = 10;  // must be known at compile time now

  mavex::Matrix<float, n, n> I;  // rotation matrix (zero-initialized)
  mavex::Vector<float, n> v;

  for (std::size_t i = 0; i < n; ++i) {
    v(i, 0) = 2.0f;
  }

  I(0, 0) = 2.0f;
  I(1, 1) = 10.0f;
  I(2, 2) = 5.0f;

  std::cout << "Result:\n";
  for (std::size_t i = 0; i < n; ++i) {
    for (std::size_t j = 0; j < n; ++j) {
      std::cout << I(i, j) << ' ';
    }
    std::cout << '\n';
  }

  std::cout << "velocity vector: \n";
  for (std::size_t i = 0; i < n; ++i) {
    std::cout << v(i, 0) << '\n';
  }

  mavex::Vector<float, n> result = mavex::matrixMult(I, v);

  std::cout << "rotated vector: \n";
  for (std::size_t i = 0; i < n; ++i) {
    std::cout << result(i, 0) << '\n';
  }

  float norm = mavex::vecNorm(v);
  std::cout << norm << '\n';
  return 0;
}