#
# Copyright (c) The acados authors.
#
# This file is part of acados.
#
# Licensed under the 2-Clause BSD License.



cmake_minimum_required(VERSION 3.13)

project(atom_4ws_nmpc)

# build options.

option(BUILD_ACADOS_SOLVER_LIB "Should the solver library acados_solver_atom_4ws_nmpc be build?" OFF)
option(BUILD_ACADOS_OCP_SOLVER_LIB "Should the OCP solver library acados_ocp_solver_atom_4ws_nmpc be build?" OFF)
option(BUILD_ACADOS_OCP_SOLVER_STATIC_LIB "Should the static OCP solver library acados_ocp_solver_atom_4ws_nmpc_static be built?" OFF)
option(BUILD_EXAMPLE "Should the example main_atom_4ws_nmpc be build?" OFF)
option(BUILD_EXAMPLE_STATIC "Should the example main_atom_4ws_nmpc be build linking to the static OCP solver library?" OFF)
option(BUILD_SIM_EXAMPLE "Should the simulation example main_sim_atom_4ws_nmpc be build?" OFF)
option(BUILD_ACADOS_SIM_SOLVER_LIB "Should the simulation solver library acados_sim_solver_atom_4ws_nmpc be build?" OFF)


if(CMAKE_CXX_COMPILER_ID MATCHES "GNU" AND CMAKE_SYSTEM_NAME MATCHES "Windows")
    # MinGW: remove prefix and change suffix to match MSVC
    # (such that MATLAB mex recognizes the libraries)
    set(CMAKE_SHARED_LIBRARY_PREFIX "")
    set(CMAKE_IMPORT_LIBRARY_SUFFIX ".lib")
    set(CMAKE_IMPORT_LIBRARY_PREFIX "")
    set(CMAKE_STATIC_LIBRARY_SUFFIX ".lib")
    set(CMAKE_STATIC_LIBRARY_PREFIX "")
endif()


if(CMAKE_CXX_COMPILER_ID MATCHES "MSVC")
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_RELEASE /home/husain5/MATLAB-Autoware/dSPACE_parking/Acados/c_generated_atom)
    set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY_RELEASE /home/husain5/MATLAB-Autoware/dSPACE_parking/Acados/c_generated_atom)
    set(CMAKE_LIBRARY_OUTPUT_DIRECTORY_RELEASE /home/husain5/MATLAB-Autoware/dSPACE_parking/Acados/c_generated_atom)
endif()


# object target names
set(MODEL_OBJ model_atom_4ws_nmpc)
set(OCP_OBJ ocp_atom_4ws_nmpc)
set(SIM_OBJ sim_atom_4ws_nmpc)
# model
set(MODEL_SRC
    atom_4ws_nmpc_model/atom_4ws_nmpc_expl_ode_fun.c
    atom_4ws_nmpc_model/atom_4ws_nmpc_expl_vde_forw.c
    atom_4ws_nmpc_model/atom_4ws_nmpc_expl_vde_adj.c
)
add_library(${MODEL_OBJ} OBJECT ${MODEL_SRC} )


# optimal control problem - mostly CasADi exports
if(${BUILD_ACADOS_SOLVER_LIB} OR ${BUILD_ACADOS_OCP_SOLVER_LIB} OR ${BUILD_ACADOS_OCP_SOLVER_STATIC_LIB} OR ${BUILD_EXAMPLE})
    set(OCP_SRC

        atom_4ws_nmpc_constraints/atom_4ws_nmpc_constr_h_0_fun.c
        atom_4ws_nmpc_constraints/atom_4ws_nmpc_constr_h_0_fun_jac_uxt_zt.c
        atom_4ws_nmpc_constraints/atom_4ws_nmpc_constr_h_fun.c
        atom_4ws_nmpc_constraints/atom_4ws_nmpc_constr_h_fun_jac_uxt_zt.c
        atom_4ws_nmpc_constraints/atom_4ws_nmpc_constr_h_e_fun.c
        atom_4ws_nmpc_constraints/atom_4ws_nmpc_constr_h_e_fun_jac_uxt_zt.c
        acados_solver_atom_4ws_nmpc.c
    )
    add_library(${OCP_OBJ} OBJECT ${OCP_SRC})
endif()
# for sim solver
if(${BUILD_ACADOS_SOLVER_LIB} OR ${BUILD_EXAMPLE}
    OR ${BUILD_SIM_EXAMPLE} OR ${BUILD_ACADOS_SIM_SOLVER_LIB})
    set(SIM_SRC acados_sim_solver_atom_4ws_nmpc.c)
    add_library(${SIM_OBJ} OBJECT ${SIM_SRC})
endif()
# for target example
set(EX_SRC main_atom_4ws_nmpc.c)
set(EX_EXE main_atom_4ws_nmpc)
set(EXTERNAL_DIR)
set(EXTERNAL_LIB)

# set some search paths for preprocessor and linker
set(ACADOS_INCLUDE_PATH /home/husain5/acados/include CACHE PATH "Define the path which contains the include directory for acados.")
set(ACADOS_LIB_PATH /home/husain5/acados/lib CACHE PATH "Define the path which contains the lib directory for acados.")

# c-compiler flags for debugging
set(CMAKE_C_FLAGS_DEBUG "-O0 -ggdb")

set(CMAKE_C_FLAGS "-fPIC -std=c99   -O2  ")
#-fno-diagnostics-show-line-numbers -g

set(ACADOS_INCLUDE_PATHS
   ${ACADOS_INCLUDE_PATH}
   ${ACADOS_INCLUDE_PATH}/acados
   ${ACADOS_INCLUDE_PATH}/blasfeo/include
   ${ACADOS_INCLUDE_PATH}/hpipm/include
)

include_directories(${ACADOS_INCLUDE_PATHS})

# linker flags
link_directories(${ACADOS_LIB_PATH})

# link to libraries
if(UNIX)
    set(ACADOS_LINK_LIBS acados hpipm blasfeo m  CACHE STRING "Define what libs to link with acados solver")
else()
    set(ACADOS_LINK_LIBS acados hpipm blasfeo  CACHE STRING "Define what libs to link with acados solver")
endif()

link_libraries(${ACADOS_LINK_LIBS})

# the targets
# bundled_shared_lib
if(${BUILD_ACADOS_SOLVER_LIB})
    set(LIB_ACADOS_SOLVER acados_solver_atom_4ws_nmpc)
    add_library(${LIB_ACADOS_SOLVER} SHARED
    $<TARGET_OBJECTS:${MODEL_OBJ}>
    $<TARGET_OBJECTS:${OCP_OBJ}>
    $<TARGET_OBJECTS:${SIM_OBJ}>)
    install(TARGETS ${LIB_ACADOS_SOLVER} DESTINATION ${CMAKE_INSTALL_PREFIX})
endif(${BUILD_ACADOS_SOLVER_LIB})

# ocp_shared_lib
if(${BUILD_ACADOS_OCP_SOLVER_LIB})
    set(LIB_ACADOS_OCP_SOLVER acados_ocp_solver_atom_4ws_nmpc)
    add_library(${LIB_ACADOS_OCP_SOLVER} SHARED
    $<TARGET_OBJECTS:${MODEL_OBJ}>
    $<TARGET_OBJECTS:${OCP_OBJ}>)
    # Specify libraries or flags to use when linking a given target and/or its dependents.
    target_link_libraries(${LIB_ACADOS_OCP_SOLVER} PRIVATE ${EXTERNAL_LIB})
    target_link_directories(${LIB_ACADOS_OCP_SOLVER} PRIVATE ${EXTERNAL_DIR})
    install(TARGETS ${LIB_ACADOS_OCP_SOLVER} DESTINATION ${CMAKE_INSTALL_PREFIX})
endif(${BUILD_ACADOS_OCP_SOLVER_LIB})

# ocp_static_lib
if(${BUILD_ACADOS_OCP_SOLVER_STATIC_LIB})
    set(LIB_ACADOS_OCP_SOLVER_STATIC acados_ocp_solver_atom_4ws_nmpc_static)
    add_library(${LIB_ACADOS_OCP_SOLVER_STATIC} STATIC
        $<TARGET_OBJECTS:${MODEL_OBJ}>
        $<TARGET_OBJECTS:${OCP_OBJ}>
    )
    target_link_libraries(${LIB_ACADOS_OCP_SOLVER_STATIC} PRIVATE ${EXTERNAL_LIB})
    target_link_directories(${LIB_ACADOS_OCP_SOLVER_STATIC} PRIVATE ${EXTERNAL_DIR})
    install(TARGETS ${LIB_ACADOS_OCP_SOLVER_STATIC} DESTINATION ${CMAKE_INSTALL_PREFIX})
endif(${BUILD_ACADOS_OCP_SOLVER_STATIC_LIB})

# example
if(${BUILD_EXAMPLE})
    add_executable(${EX_EXE} ${EX_SRC}
    $<TARGET_OBJECTS:${MODEL_OBJ}>
    $<TARGET_OBJECTS:${OCP_OBJ}>
        $<TARGET_OBJECTS:${SIM_OBJ}>)
    install(TARGETS ${EX_EXE} DESTINATION ${CMAKE_INSTALL_PREFIX})
endif(${BUILD_EXAMPLE})

# example linking to static lib
if(${BUILD_EXAMPLE_STATIC})
    add_executable(${EX_EXE} ${EX_SRC}
    )
    install(TARGETS ${EX_EXE} DESTINATION ${CMAKE_INSTALL_PREFIX})
    target_link_libraries(${EX_EXE} PRIVATE ${LIB_ACADOS_OCP_SOLVER_STATIC} ${EXTERNAL_LIB})
endif(${BUILD_EXAMPLE_STATIC})

# example_sim
if(${BUILD_SIM_EXAMPLE})
    set(EX_SIM_SRC main_sim_atom_4ws_nmpc.c)
    set(EX_SIM_EXE main_sim_atom_4ws_nmpc)
    add_executable(${EX_SIM_EXE} ${EX_SIM_SRC} $<TARGET_OBJECTS:${MODEL_OBJ}> $<TARGET_OBJECTS:${SIM_OBJ}>)
    install(TARGETS ${EX_SIM_EXE} DESTINATION ${CMAKE_INSTALL_PREFIX})
endif(${BUILD_SIM_EXAMPLE})

# sim_shared_lib
if(${BUILD_ACADOS_SIM_SOLVER_LIB})
    set(LIB_ACADOS_SIM_SOLVER acados_sim_solver_atom_4ws_nmpc)
    add_library(${LIB_ACADOS_SIM_SOLVER} SHARED $<TARGET_OBJECTS:${MODEL_OBJ}> $<TARGET_OBJECTS:${SIM_OBJ}>)
    install(TARGETS ${LIB_ACADOS_SIM_SOLVER} DESTINATION ${CMAKE_INSTALL_PREFIX})
endif(${BUILD_ACADOS_SIM_SOLVER_LIB})

# unset options for clean cmake cache on subsequent cmake runs
unset(BUILD_ACADOS_SOLVER_LIB CACHE)
unset(BUILD_ACADOS_OCP_SOLVER_LIB CACHE)
unset(BUILD_ACADOS_OCP_SOLVER_STATIC_LIB CACHE)
unset(BUILD_EXAMPLE CACHE)
unset(BUILD_EXAMPLE_STATIC CACHE)
unset(BUILD_SIM_EXAMPLE CACHE)
unset(BUILD_ACADOS_SIM_SOLVER_LIB CACHE)
