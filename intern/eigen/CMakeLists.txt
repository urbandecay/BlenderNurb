# SPDX-FileCopyrightText: 2015 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

set(INC
  .
)

set(INC_SYS
)

set(SRC
  eigen_capi.h

  intern/eigenvalues.cc
  intern/linear_solver.cc
  intern/matrix.cc
  intern/svd.cc

  intern/eigenvalues.h
  intern/linear_solver.h
  intern/matrix.h
  intern/svd.h
)

set(LIB
  PRIVATE bf::dependencies::eigen
)

# Optimize the dense SVD used by spline fitting while retaining the project's
# floating-point contraction and precision flags.
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  set_property(SOURCE intern/svd.cc APPEND PROPERTY
    COMPILE_OPTIONS "$<$<CONFIG:Release>:-O3>"
  )
endif()

blender_add_lib(bf_intern_eigen "${SRC}" "${INC}" "${INC_SYS}" "${LIB}")
