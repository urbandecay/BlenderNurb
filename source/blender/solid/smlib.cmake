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

  # SMLib's serial intersector tests surface coincidence before rejecting disjoint
  # trimmed faces. Hoist its own conservative face bounds out of the pair loop.
  # Generate in the build tree so the external checkout stays untouched.
  set(_intersector "${_smlib_source}/SMLib/src/SmTopologyIntersector.cpp")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_intersector}")
  file(READ "${_intersector}" _source)
  set(_loop "  for(ii=0;ii<lNumFaces1;ii++)")
  set(_test "          // For coincident surfaces, all we have to do is Relate() them,")
  string(FIND "${_source}" "${_loop}" _loop_pos)
  string(FIND "${_source}" "${_test}" _test_pos)
  if(_loop_pos GREATER_EQUAL 0 AND _test_pos GREATER _loop_pos)
    set(_bounds [=[
  std::vector<SmExtent3d> bounds1(lNumFaces1), bounds2(lNumFaces2);
  for(ii=0; ii<lNumFaces1; ++ii) { SER(sFaces1[ii]->CalculateBoundingBox(bounds1[ii])); }
  for(jj=0; jj<lNumFaces2; ++jj) { SER(sFaces2[jj]->CalculateBoundingBox(bounds2[jj])); }
]=])
    set(_reject [=[
          if (bounds1[ii].AreDisjoint(bounds2[jj], 2.0*dTol)) { continue; }
]=])
    string(SUBSTRING "${_source}" 0 ${_loop_pos} _head)
    math(EXPR _length "${_test_pos} - ${_loop_pos}")
    string(SUBSTRING "${_source}" ${_loop_pos} ${_length} _body)
    string(SUBSTRING "${_source}" ${_test_pos} -1 _tail)
    set(_generated "${CMAKE_CURRENT_BINARY_DIR}/SmTopologyIntersector.cpp")
    file(CONFIGURE OUTPUT "${_generated}" CONTENT "@_head@@_bounds@@_body@@_reject@@_tail@" @ONLY)
    list(REMOVE_ITEM _smlib_files "${_intersector}")
    list(APPEND _smlib_files "${_generated}")
  else()
    message(WARNING "Unrecognized SMLib intersector. Using the original face pair loop.")
  endif()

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
