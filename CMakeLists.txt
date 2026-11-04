cmake_minimum_required(VERSION 3.12)

project(physics_RT
        DESCRIPTION "The Physics Building Blocks for Ballance"
        HOMEPAGE_URL https://github.com/doyaGu/physics_RT
        LANGUAGES C CXX
)

set(CMAKE_CXX_STANDARD 98)
set(CMAKE_CXX_STANDARD_REQUIRED YES)
set(CMAKE_CXX_EXTENSIONS YES)

# Add path for custom modules
list(INSERT CMAKE_MODULE_PATH 0 "${CMAKE_CURRENT_SOURCE_DIR}/CMake")

if (NOT WIN32)
    message(FATAL_ERROR "Only support Windows.")
endif ()

# Use relative paths
if (WIN32)
    set(CMAKE_USE_RELATIVE_PATHS TRUE)
    set(CMAKE_SUPPRESS_REGENERATION TRUE)
endif ()

# Use folders to organize targets in an IDE
set_property(GLOBAL PROPERTY USE_FOLDERS ON)
set_property(GLOBAL PROPERTY PREDEFINED_TARGETS_FOLDER "CMakeTargets")

if (NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    message(STATUS "Setting build type to 'Release' as no build type was specified")
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Choose the build type (Debug/Release)" FORCE)
endif ()

if (CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    set(CMAKE_INSTALL_PREFIX "${PROJECT_SOURCE_DIR}/install" CACHE PATH "The root directory of the installation" FORCE)
    message(STATUS "Setting default install directory to ${CMAKE_INSTALL_PREFIX} as no install directory was specified")
endif ()

add_compile_definitions($<$<CONFIG:DEBUG>:DEBUG>)

# Disable msvc unsafe warnings
add_compile_definitions(
        $<$<C_COMPILER_ID:MSVC>:_CRT_SECURE_NO_WARNINGS>
        $<$<C_COMPILER_ID:MSVC>:_CRT_NONSTDC_NO_WARNINGS>
)

find_package(VirtoolsSDK REQUIRED)

if (NOT CMAKE_SIZEOF_VOID_P EQUAL 4)
    message(FATAL_ERROR "physics_RT requires a 32-bit (Win32) build")
endif ()

# The retail DLL contains Ipion's modified Qhull, version "ipion 99/07/10".
# Its facet ordering is part of collision behaviour; Qhull 8 is not equivalent.
# FORCE also corrects build directories previously configured with REENTRANT.
set(IVP_REENTRANT_QHULL OFF CACHE BOOL "Use the bundled original convex hull builder" FORCE)
set(IVP_INCLUDE_QHULL ON CACHE BOOL "Include the original convex hull builder" FORCE)

# Ipion Virtual Physics: use the upstream source lists and dependencies.
option(IVP_ENABLE_X87_EMULATION "Reproduce extended precision, rounding and write-back rules" ON)
add_subdirectory(ivp)

aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/Behaviors PHYSICS_RT_BEHAVIORS_SOURCES)

add_library(physics_RT SHARED
        physics_RT.cpp
        CKIpionManager.cpp
        CKIpionManager.h
        PhysicsCallback.cpp
        PhysicsCallback.h
        PhysicsContact.cpp
        PhysicsContact.h
        PhysicsObject.cpp
        PhysicsObject.h
        PhysicsState.cpp
        PhysicsState.h
        PhysicsStateClock.h
        ${PHYSICS_RT_BEHAVIORS_SOURCES}
)
target_include_directories(physics_RT PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(physics_RT PRIVATE
        ivp_controller ivp_compact_builder ivp_physics ivp_collision
        CK2 VxMath
)
if (IVP_ENABLE_X87_EMULATION)
    ivp_enable_numerical_ipo(physics_RT)
endif ()

option(PHYSICS_RT_ENABLE_DIAGNOSTICS "Export internal physics diagnostics" OFF)
if (PHYSICS_RT_ENABLE_DIAGNOSTICS)
    target_sources(physics_RT PRIVATE
            Diagnostics/PhysicsCoreDiagnostics.cpp
            Diagnostics/PhysicsContactDiagnostics.cpp
            Diagnostics/PhysicsSolverDiagnostics.cpp
            Diagnostics/PhysicsDiagnostics.h
            Diagnostics/PhysicsDiagnosticAccess.h
    )
    target_compile_features(physics_RT PRIVATE cxx_std_11)
endif ()
target_compile_definitions(physics_RT PRIVATE
        PHYSICS_RT_ENABLE_DIAGNOSTICS=$<BOOL:${PHYSICS_RT_ENABLE_DIAGNOSTICS}>
)

option(PHYSICS_RT_BUILD_PARITY_TESTS "Build original-image differential tests" OFF)
if (IVP_BUILD_TESTS OR PHYSICS_RT_BUILD_PARITY_TESTS)
    enable_testing()
endif ()
if (PHYSICS_RT_BUILD_PARITY_TESTS)
    if (NOT PHYSICS_RT_ENABLE_DIAGNOSTICS)
        message(FATAL_ERROR "Differential tests require PHYSICS_RT_ENABLE_DIAGNOSTICS=ON")
    endif ()
    add_subdirectory(tests)
endif ()

