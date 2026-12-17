#pragma once
// MuJoCo 3.12's optional mjsan.h stack shims put GNU attributes after the
// declarator of inline function definitions; GCC rejects that syntax. The
// installed external MuJoCo binary is unsanitized, and we do not call those
// shims. Suppress only that optional external shim header, restoring its include
// guard immediately. -fsanitize still instruments our C/C++ translation units.
#if defined(__GNUC__) && !defined(__clang__) && defined(__SANITIZE_ADDRESS__)
#pragma push_macro("MUJOCO_INCLUDE_MJSAN_H_")
#define MUJOCO_INCLUDE_MJSAN_H_
#include <mujoco/mujoco.h>
#pragma pop_macro("MUJOCO_INCLUDE_MJSAN_H_")
#else
#include <mujoco/mujoco.h>
#endif
