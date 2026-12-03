# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

set(SMLIB_SOURCE_DIR "" CACHE PATH "Root of the NVIDIA USD BRep source checkout")
set(SMLIB_LIBRARY_DIR "" CACHE PATH "Optional directory containing matching SMLib and SM_API shared libraries")

set(_smlib_source "${SMLIB_SOURCE_DIR}/source")
if(NOT EXISTS "${_smlib_source}/SMLib/inc/SmBrep.h" OR
   NOT EXISTS "${_smlib_source}/SM_API/inc/SmApiBrep.h")
  message(FATAL_ERROR "WITH_SOLID_SMLIB requires SMLIB_SOURCE_DIR pointing to a USD BRep checkout")
endif()

set(_smlib_headers "${_smlib_source}/SMLib/inc")
set(_smlib_api_headers "${_smlib_source}/SM_API/inc")
add_library(bf_smlib INTERFACE)
target_include_directories(bf_smlib SYSTEM INTERFACE "${_smlib_headers}" "${_smlib_api_headers}")
if(SMLIB_LIBRARY_DIR)
  find_library(_smlib_library NAMES SMLib PATHS "${SMLIB_LIBRARY_DIR}"
    NO_DEFAULT_PATH NO_CACHE REQUIRED)
  find_library(_smlib_api_library NAMES SM_API PATHS "${SMLIB_LIBRARY_DIR}"
    NO_DEFAULT_PATH NO_CACHE REQUIRED)
  target_link_libraries(bf_smlib INTERFACE "${_smlib_api_library}" "${_smlib_library}")
else()
  file(GLOB _smlib_files CONFIGURE_DEPENDS "${_smlib_source}/SMLib/src/*.cpp")
  list(FILTER _smlib_files EXCLUDE REGEX "/StdAfx[.]cpp$")
  add_library(bf_smlib_kernel STATIC ${_smlib_files})
  add_library(bf_smlib_api STATIC
    "${_smlib_source}/SM_API/src/SmApiBrep.cpp"
    "${_smlib_source}/SM_API/src/SmApiGeneral.cpp"
  )
  foreach(_target bf_smlib_kernel bf_smlib_api)
    set_target_properties(${_target} PROPERTIES
      CXX_STANDARD 17
      CXX_STANDARD_REQUIRED ON
      POSITION_INDEPENDENT_CODE ON
    )
    target_include_directories(${_target} SYSTEM PRIVATE "${_smlib_headers}" "${_smlib_api_headers}")
  endforeach()
  target_compile_definitions(bf_smlib_api PRIVATE SM_API_EXPORTS)
  target_link_libraries(bf_smlib_kernel PRIVATE ${CMAKE_DL_LIBS} Threads::Threads)
  target_link_libraries(bf_smlib_api PRIVATE bf_smlib_kernel)
  target_link_libraries(bf_smlib INTERFACE bf_smlib_api)
endif()

target_sources(bf_solid_analytic PRIVATE
  boolean_smlib.cc
  boolean_smlib.hh
  boolean_smlib_result.hh
  smlib.cmake
)
target_compile_definitions(bf_solid_analytic PRIVATE WITH_SOLID_SMLIB)
target_link_libraries(bf_solid_analytic PRIVATE bf_smlib)
