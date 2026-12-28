#pragma once

#include "model.hpp"

namespace soccat {

// Input scaling, three ELU layers and a linear one. No allocation, no exceptions, no library.
void run_network(const Model& model, const InputVec& input, JointVec& output) noexcept;

}  // namespace soccat
