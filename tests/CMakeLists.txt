###############################################################################
# IEEE 1666.1 SystemC-AMS Conformance Test Suite
###############################################################################

set(_ams_extra_libs "")
if(NOT TARGET SystemC::systemc)
  set(_sc_root "")
  if(SYSTEMC_HOME)
    set(_sc_root "${SYSTEMC_HOME}")
  elseif(DEFINED ENV{SYSTEMC_HOME})
    set(_sc_root "$ENV{SYSTEMC_HOME}")
  endif()

  find_library(SYSTEMC_LIBRARY
    NAMES systemc
    PATHS
      "${_sc_root}/lib"
      "${_sc_root}/lib64"
      "${_sc_root}/lib-macosarm64"
      "${_sc_root}/lib-macosx64"
      "${_sc_root}/lib-linux64"
    NO_DEFAULT_PATH)
  if(NOT SYSTEMC_LIBRARY)
    find_library(SYSTEMC_LIBRARY NAMES systemc)
  endif()
  if(NOT SYSTEMC_LIBRARY)
    message(FATAL_ERROR "Could not locate libsystemc for SystemC-AMS tests")
  endif()
  list(APPEND _ams_extra_libs "${SYSTEMC_LIBRARY}")
endif()

function(add_ams_conformance_test target_name source_file)
  add_executable(${target_name} ${source_file})
  target_link_libraries(${target_name} PRIVATE systemc-ams ${_ams_extra_libs})
  target_compile_features(${target_name} PRIVATE cxx_std_17)
  add_test(NAME ${target_name} COMMAND ${target_name}
           WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}")
endfunction()

add_ams_conformance_test(ams_tdf_moc test_tdf_moc.cpp)
add_ams_conformance_test(ams_lsf_moc test_lsf_moc.cpp)
add_ams_conformance_test(ams_eln_moc test_eln_moc.cpp)
add_ams_conformance_test(ams_tdf_de_converters test_tdf_de_converters.cpp)
add_ams_conformance_test(ams_lsf_eln_converters test_lsf_eln_converters.cpp)
add_ams_conformance_test(ams_ac_and_tracing test_ac_and_tracing.cpp)
add_ams_conformance_test(ams_dynamic_tdf_and_cuts test_dynamic_tdf_and_cuts.cpp)
add_ams_conformance_test(ams_lsf_eln_ac_noise test_lsf_eln_ac_noise.cpp)
add_ams_conformance_test(ams_ac_dc_nonzero_phase test_ac_dc_nonzero_phase.cpp)
add_ams_conformance_test(ams_converter_tracing test_converter_tracing.cpp)

# Optional AMS1666_1-09 SV <-> SystemC-AMS mixed-signal co-simulation via Verilator --sc
find_program(VERILATOR_EXECUTABLE
  NAMES verilator
  HINTS
    /opt/homebrew/bin
    /usr/local/verilator/bin
    /usr/local/bin)

if(VERILATOR_EXECUTABLE)
  execute_process(
    COMMAND "${VERILATOR_EXECUTABLE}" --getenv VERILATOR_ROOT
    OUTPUT_VARIABLE VERILATOR_ROOT_DIR
    OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE _vroot_rc)

  # Resolve SystemC include and library directories for verilator --sc
  set(_v_sc_inc "")
  set(_v_sc_lib "")
  if(TARGET SystemC::systemc)
    get_target_property(_v_sc_inc_list SystemC::systemc INTERFACE_INCLUDE_DIRECTORIES)
    if(_v_sc_inc_list)
      list(GET _v_sc_inc_list 0 _v_sc_inc)
    endif()
    get_target_property(_v_sc_loc SystemC::systemc LOCATION)
    if(_v_sc_loc)
      get_filename_component(_v_sc_lib "${_v_sc_loc}" DIRECTORY)
    endif()
  endif()
  if(NOT _v_sc_inc)
    if(SYSTEMC_HOME)
      set(_v_sc_inc "${SYSTEMC_HOME}/include")
    elseif(DEFINED ENV{SYSTEMC_HOME})
      set(_v_sc_inc "$ENV{SYSTEMC_HOME}/include")
    endif()
  endif()
  if(NOT _v_sc_lib)
    if(SYSTEMC_LIBRARY)
      get_filename_component(_v_sc_lib "${SYSTEMC_LIBRARY}" DIRECTORY)
    elseif(_v_sc_inc)
      get_filename_component(_v_sc_root "${_v_sc_inc}" DIRECTORY)
      set(_v_sc_lib "${_v_sc_root}/lib")
    endif()
  endif()

  if(_vroot_rc EQUAL 0 AND EXISTS "${VERILATOR_ROOT_DIR}/include/verilated.cpp" AND _v_sc_inc AND _v_sc_lib)
    message(STATUS "Found Verilator: ${VERILATOR_EXECUTABLE} (VERILATOR_ROOT=${VERILATOR_ROOT_DIR})")
    set(_v_sv_src "${CMAKE_CURRENT_SOURCE_DIR}/sv/pwm_dac_ctrl.sv")
    set(_v_out_dir "${CMAKE_CURRENT_BINARY_DIR}/verilator_pwm_dac_ctrl")
    set(_v_all_cpp "${_v_out_dir}/Vpwm_dac_ctrl__ALL.cpp")
    set(_v_hdr "${_v_out_dir}/Vpwm_dac_ctrl.h")

    add_custom_command(
      OUTPUT "${_v_all_cpp}" "${_v_hdr}"
      COMMAND "${CMAKE_COMMAND}" -E make_directory "${_v_out_dir}"
      COMMAND "${CMAKE_COMMAND}" -E env
        "SYSTEMC_INCLUDE=${_v_sc_inc}"
        "SYSTEMC_LIBDIR=${_v_sc_lib}"
        "${VERILATOR_EXECUTABLE}"
        --sc
        --prefix Vpwm_dac_ctrl
        --top-module pwm_dac_ctrl
        --Mdir "${_v_out_dir}"
        --threads 1
        "${_v_sv_src}"
      COMMAND "${CMAKE_COMMAND}" -E env
        "SYSTEMC_INCLUDE=${_v_sc_inc}"
        "SYSTEMC_LIBDIR=${_v_sc_lib}"
        make -C "${_v_out_dir}" -f Vpwm_dac_ctrl.mk Vpwm_dac_ctrl__ALL.cpp
      DEPENDS "${_v_sv_src}"
      COMMENT "Verilating sv/pwm_dac_ctrl.sv for SystemC-AMS co-simulation")

    set(_v_runtime_srcs "${VERILATOR_ROOT_DIR}/include/verilated.cpp")
    if(EXISTS "${VERILATOR_ROOT_DIR}/include/verilated_threads.cpp")
      list(APPEND _v_runtime_srcs "${VERILATOR_ROOT_DIR}/include/verilated_threads.cpp")
    endif()

    add_executable(ams_sv_ams_cosim
      test_sv_ams_cosim.cpp
      "${_v_all_cpp}"
      ${_v_runtime_srcs})
    target_include_directories(ams_sv_ams_cosim PRIVATE
      "${_v_out_dir}"
      "${VERILATOR_ROOT_DIR}/include"
      "${VERILATOR_ROOT_DIR}/include/vltstd")
    target_compile_definitions(ams_sv_ams_cosim PRIVATE VM_SC=1)
    target_link_libraries(ams_sv_ams_cosim PRIVATE systemc-ams ${_ams_extra_libs})
    target_compile_features(ams_sv_ams_cosim PRIVATE cxx_std_17)
    add_test(NAME ams_sv_ams_cosim COMMAND ams_sv_ams_cosim
             WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}")
  else()
    message(STATUS "Verilator found but VERILATOR_ROOT or SystemC paths unavailable; skipping ams_sv_ams_cosim")
  endif()
else()
  message(STATUS "Verilator not found; skipping ams_sv_ams_cosim")
endif()
