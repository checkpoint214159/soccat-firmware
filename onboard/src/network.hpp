#pragma once

#include "model.hpp"

namespace soccat {

// Input scaling, three ELU layers and a linear one. No allocation, no exceptions, no library.
void run_network(const Model& model, const InputVec& input, JointVec& output) noexcept;

// The largest difference from the model's recorded answers, in rad; NaN if one is not a number.
float largest_error(const Model& model) noexcept;
inline constexpr float kMaxError = 1e-4f;  // rad; more than this means a damaged file or a miscompiled program

}  // namespace soccat
