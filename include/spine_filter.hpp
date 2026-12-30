#pragma once
#include <cstddef>
namespace spine_filter {
bool gram(const double* h, std::ptrdiff_t rows, double* out);
bool gain(const double* p, const double* h, std::ptrdiff_t rows, const double* residual, double* out);
}
