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

  # The intersection solver repeatedly samples quadratic-by-linear ruled surfaces.
  # Give the compiler constant loop bounds for the two frequent jet orders, while
  # retaining the kernel's original basis, knot-side, error and summation logic.
  set(_srf_eval "${_smlib_source}/SMLib/src/NL_SrfNurb.cpp")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_srf_eval}")
  file(SHA256 "${_srf_eval}" _srf_hash)
  if(_srf_hash STREQUAL "c0ac312b91b29e0774dd691ac8bb2e2262505bfdef1163427acc4f45fa7acdcf")
    file(READ "${_srf_eval}" _source)
    string(FIND "${_source}" "NL_FLAG N_SrfBasisDerivs(" _start)
    string(FIND "${_source}" "} /* end N_SrfBasisDerivs */" _end)
    math(EXPR _length "${_end} - ${_start} + 1")
    string(SUBSTRING "${_source}" ${_start} ${_length} _basis)
    string(REPLACE "NL_FLAG N_SrfBasisDerivs("
      "template<int Order> static NL_FLAG ruled_basis(" _special "${_basis}")
    string(REPLACE "p = sur->p;" "p = 2; udr = vdr = Order; mfl = NL_TRUE;" _special "${_special}")
    string(REPLACE "q = sur->q;" "q = 1;" _special "${_special}")
    # Keep the vendor recurrence but specialize the derivative order and
    # use a local 3-by-2 control block for the common ruled surface jet.
    string(REPLACE "template<int Order>" "template<int Order, typename Matrix>" _special "${_special}")
    string(REPLACE "NL_BASISDERIVATIVES&" "Matrix&" _special "${_special}")
    string(REPLACE "N_ComputeDerivatives(p, mder, ndu, DU);"
      "N_ComputeDerivativesImpl<Order>(2, Order, ndu, DU);" _special "${_special}")
    string(REPLACE "N_ComputeDerivatives(q, mder, ndu, DV);"
      "N_ComputeDerivativesImpl<1>(1, 1, ndu, DV);" _special "${_special}")
    string(REPLACE "static NL_NOINLINE NL_VOID N_ComputeDerivativesImpl("
      "static NL_INLINE NL_VOID N_ComputeDerivativesImpl(" _source "${_source}")
    set(_dispatch [=[
    if (sur->p == 2 && sur->q == 1 && mfl == NL_TRUE && udr == vdr) {
        if (udr == 1) return ruled_basis<1>(sur,u,v,ufl,vfl,mfl,udr,vdr,BD,usp,vsp);
        if (udr == 2) return ruled_basis<2>(sur,u,v,ufl,vfl,mfl,udr,vdr,BD,usp,vsp);
    }
]=])
    string(REPLACE "NL_FLAG error = NL_NO;" "${_dispatch}NL_FLAG error = NL_NO;" _generic "${_basis}")
    string(REPLACE "${_basis}" "${_special}\n\n${_generic}" _source "${_source}")
    set(_matrix [=[
  if (p == 2 && q == 1 && bUpper && udr == vdr) {
    if (udr == 1) return N_ComputeDerivativeMatrixSpec(bNoW,bNoZ,TRUE,2,1,1,1,Pw,l2,l3,BD,SD);
    if (udr == 2) return N_ComputeDerivativeMatrixSpec(bNoW,bNoZ,TRUE,2,1,2,2,Pw,l2,l3,BD,SD);
  }
]=])
    set(_call "N_ComputeDerivativeMatrixSpec(bNoW, bNoZ, bUpper, p, q, udr, vdr, Pw, l2, l3, BD, SD);")
    string(REPLACE "${_call}" "${_matrix}${_call}" _source "${_source}")
    string(REPLACE "NL_INLINE NL_VOID N_ComputeDerivativeMatrixSpec"
      "template<typename Matrix> NL_INLINE NL_VOID N_ComputeDerivativeMatrixSpec" _source "${_source}")
    string(REPLACE "NL_BASISDERIVATIVES  & BD," "Matrix & BD," _source "${_source}")
    set(_entry [=[
template<int Order>
static NL_FLAG ruled_jet(NL_SURFACE *sur, NL_PARAMETER u, NL_PARAMETER v,
                          NL_FLAG ufl, NL_FLAG vfl, NL_POINT **SD)
{
    NL_REAL basis[Order+1][Order+1][3][2];
    NL_INDEX usp, vsp;
    const NL_FLAG error = ruled_basis<Order>(sur,u,v,ufl,vfl,NL_TRUE,Order,Order,basis,&usp,&vsp);
    if (error == NL_YES) return error;
    NL_CPOINT **Pw = sur->net->Pw;
    N_ComputeDerivativeMatrixSpec(Pw[0][0].w == NL_NOW, Pw[0][0].z == NL_NOZ,
                                  NL_TRUE, 2, 1, Order, Order, Pw, usp-2, vsp-1, basis, SD);
    return error;
}
]=])
    set(_entry_dispatch [=[
    if (sur && sur->p == 2 && sur->q == 1 && mfl == NL_TRUE && udr == vdr) {
        if (udr == 1) return ruled_jet<1>(sur,u,v,ufl,vfl,SD);
        if (udr == 2) return ruled_jet<2>(sur,u,v,ufl,vfl,SD);
    }
]=])
    string(REPLACE "NL_FLAG N_SrfDerivs\n  (" "${_entry}\nNL_FLAG N_SrfDerivs\n  (" _source "${_source}")
    string(REPLACE "NL_PRIVATE NL_STRING rname = _T(\"N_SrfDerivs\");"
      "${_entry_dispatch}NL_PRIVATE NL_STRING rname = _T(\"N_SrfDerivs\");" _source "${_source}")
    set(_generated "${CMAKE_CURRENT_BINARY_DIR}/NL_SrfNurb.cpp")
    file(CONFIGURE OUTPUT "${_generated}" CONTENT "@_source@" @ONLY)
    list(REMOVE_ITEM _smlib_files "${_srf_eval}")
    list(APPEND _smlib_files "${_generated}")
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
