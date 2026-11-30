#ifndef MAVEX_CORE
#define MAVEX_CORE

/*
Basic matrix operations and operators
*/

#include <cmath>   // std::sqrt
#include <cstddef> // std::size_t
#include <iostream>

namespace mavex {

// core data structure (column-major, no heap)
template <typename T, std::size_t R, std::size_t C> struct Matrix {
  T d[R * C]{}; // plain array, aggregate-friendly
  constexpr T &operator()(std::size_t r, std::size_t c) { return d[c * R + r]; }
  constexpr const T &operator()(std::size_t r, std::size_t c) const {
    return d[c * R + r];
  }
};

// A vector is just a matrix with one column
template <typename T, std::size_t N> using Vector = Matrix<T, N, 1>;

// Matrix addition: both operands must have the same size (checked at compile
// time)
template <typename T, std::size_t R, std::size_t C>
constexpr Matrix<T, R, C> operator+(const Matrix<T, R, C> &A,
                                    const Matrix<T, R, C> &B) {
  Matrix<T, R, C> out;
  for (std::size_t k = 0; k < R * C; ++k)
    out.d[k] = A.d[k] + B.d[k];
  return out;
}

// Matrix subtraction
template <typename T, std::size_t R, std::size_t C>
constexpr Matrix<T, R, C> operator-(const Matrix<T, R, C> &A,
                                    const Matrix<T, R, C> &B) {
  Matrix<T, R, C> out;
  for (std::size_t k = 0; k < R * C; ++k)
    out.d[k] = A.d[k] - B.d[k];
  return out;
}

namespace detail {
// Stops the compiler from deducing T from the scalar argument,
// so T comes only from the matrix.
template <typename T> struct Identity {
  using type = T;
};
} // namespace detail

// scalar * matrix
template <typename T, std::size_t R, std::size_t C>
constexpr Matrix<T, R, C> operator*(typename detail::Identity<T>::type k,
                                    const Matrix<T, R, C> &A) {
  Matrix<T, R, C> out;
  for (std::size_t i = 0; i < R * C; ++i)
    out.d[i] = k * A.d[i];
  return out;
}

// matrix * scalar
template <typename T, std::size_t R, std::size_t C>
constexpr Matrix<T, R, C> operator*(const Matrix<T, R, C> &A,
                                    typename detail::Identity<T>::type k) {
  return k * A;
}

// matrix / scalar
template <typename T, std::size_t R, std::size_t C>
constexpr Matrix<T, R, C> operator/(const Matrix<T, R, C> &A,
                                    typename detail::Identity<T>::type k) {
  Matrix<T, R, C> out;
  for (std::size_t i = 0; i < R * C; ++i)
    out.d[i] = A.d[i] / k;
  return out;
}

// Trace of a square matrix
template <typename T, std::size_t N> constexpr T tr(const Matrix<T, N, N> &A) {
  T trace = T(0);
  for (std::size_t i = 0; i < N; ++i) {
    trace += A(i, i);
  }
  return trace;
}

// Display a matrix inside the shell
template <typename T, std::size_t R, std::size_t C>
void disp(const Matrix<T, R, C> &A) {
  for (std::size_t i = 0; i < R; ++i) {
    for (std::size_t j = 0; j < C; ++j) {
      std::cout << A(i, j) << ' ';
    }
    std::cout << '\n';
  }
}

// Populate a matrix/vector with elements (row by row)
template <typename T, std::size_t R, std::size_t C>
void pm(Matrix<T, R, C> &m, const T (&values)[R * C]) {
  for (std::size_t i = 0; i < R; ++i) {
    for (std::size_t j = 0; j < C; ++j) {
      m(i, j) = values[i * C + j];
    }
  }
}

// Identity matrix
// Its dimension is known at compile time (as the others)
template <typename T, std::size_t N> constexpr Matrix<T, N, N> eye() {
  Matrix<T, N, N> out; // zero-initialized
  for (std::size_t i = 0; i < N; ++i) {
    out(i, i) = T(1);
  }
  return out;
}
// Matrix multiplication
// (R x K) * (K x C) -> (R x C). The shared dimension K is checked at compile
// time.
template <typename T, std::size_t R, std::size_t K, std::size_t C>
constexpr Matrix<T, R, C> matrixMult(const Matrix<T, R, K> &A,
                                     const Matrix<T, K, C> &B) {
  Matrix<T, R, C> result; // zero-initialized by the {} in Matrix
  for (std::size_t j = 0; j < C; ++j) {
    for (std::size_t k = 0; k < K; ++k) {
      for (std::size_t i = 0; i < R; ++i) {
        result(i, j) += A(i, k) * B(k, j);
      }
    }
  }
  return result;
}

// Matrix vector multiplication
// (R x C) * (C x 1) -> (R x 1)
template <typename T, std::size_t R, std::size_t C>
constexpr Vector<T, R> matrixVectorMult(const Matrix<T, R, C> &I,
                                        const Vector<T, C> &v) {
  Vector<T, R> result;
  for (std::size_t j = 0; j < C; ++j) {
    for (std::size_t i = 0; i < R; ++i) {
      result(i, 0) += I(i, j) * v(j, 0);
    }
  }
  return result;
}

// Euclidean vector norm
template <typename T, std::size_t N> T vecNorm(const Vector<T, N> &v) {
  T norm2 = 0;
  for (std::size_t i = 0; i < N; ++i) {
    norm2 += v(i, 0) * v(i, 0);
  }
  return std::sqrt(norm2);
}
// vector normalization
template <typename T, std::size_t N>
Vector<T, N> normalize(const Vector<T, N> &v) {
  Vector<T, N> out;

  const T norm = vecNorm(v);
  for (std::size_t i = 0; i < N; ++i) {
    out(i, 0) = v(i, 0) / norm;
  }
  return out;
}

// Dot product
template <typename T, std::size_t N>
constexpr T dot(const Vector<T, N> &a, const Vector<T, N> &b) {
  T value = 0;
  // check if dimensions of vectors match
  for (std::size_t i = 0; i < N; i++) {
    value += a(i, 0) * b(i, 0);
  }
  return value;
}

template <typename T, std::size_t N1, std::size_t N2>
constexpr Vector<T, 3> cross(const Vector<T, N1> &a, const Vector<T, N2> &b) {

  Vector<T, 3> result;
  result(0, 0) = a(1, 0) * b(2, 0) - a(2, 0) * b(1, 0);
  result(1, 0) = a(2, 0) * b(0, 0) - a(0, 0) * b(2, 0);
  result(2, 0) = a(0, 0) * b(1, 0) - a(1, 0) * b(0, 0);
  return result;
}

// Transpose of a matrix
template <typename T, std::size_t N> void transpose(Matrix<T, N, N> &A) {
  for (std::size_t i = 0; i < N; ++i) {
    for (std::size_t j = i + 1; j < N; ++j) {
      T tmp = A(i, j);
      A(i, j) = A(j, i);
      A(j, i) = tmp;
    }
  }
}

} // namespace mavex

#endif // MAVEX_CORE
