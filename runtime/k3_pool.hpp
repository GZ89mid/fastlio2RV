// SPDX-License-Identifier: MIT
#pragma once
#include <functional>
#include <cstddef>
namespace k3pool {
// One shared library per process. A nested call participates on its current
// A100 and borrows only idle workers. All callbacks finish before return.
// A zero result guarantees no invocation. Started work is never replayed.
unsigned run(const char* stage, unsigned cap, std::size_t blocks,
             const std::function<void(std::size_t)>& fn);
bool inside() noexcept;
unsigned limit();
unsigned reserved();
}
