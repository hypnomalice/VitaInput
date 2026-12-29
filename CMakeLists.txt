# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)

option(VITAINPUT_HOST_ONLY "Build host-only library without VitaSDK" OFF)
option(VITAINPUT_BUILD_TESTS "Build host unit tests" OFF)

if(DEFINED ENV{VITASDK} AND NOT DEFINED CMAKE_TOOLCHAIN_FILE AND NOT VITAINPUT_HOST_ONLY AND NOT VITAINPUT_BUILD_TESTS)
    set(CMAKE_TOOLCHAIN_FILE "$ENV{VITASDK}/share/vita.toolchain.cmake" CACHE PATH "VitaSDK toolchain file")
endif()

project(VitaInput VERSION 1.0.0 LANGUAGES C)

if(NOT VITA)
    set(VITAINPUT_HOST_ONLY ON)
endif()

add_library(VitaInput STATIC
    src/vinp_math.c
    src/vinp_vita.c
)
add_library(VitaInput::VitaInput ALIAS VitaInput)

set_target_properties(VitaInput PROPERTIES
    C_STANDARD 11
    C_STANDARD_REQUIRED ON
    C_EXTENSIONS OFF
)

target_include_directories(VitaInput
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_compile_options(VitaInput PRIVATE
    -Wall -Wextra -Wno-unused-parameter
    -ffunction-sections -fdata-sections
)

if(VITA)
    target_compile_options(VitaInput PRIVATE -mcpu=cortex-a9 -mfpu=neon)
    target_link_libraries(VitaInput PUBLIC
        SceCtrl_stub
        SceTouch_stub
        SceMotion_stub
        SceSysmem_stub
        m
    )
    set(VITAINPUT_PC_LIBS "-lSceCtrl_stub -lSceTouch_stub -lSceMotion_stub -lSceSysmem_stub -lm")
else()
    target_compile_definitions(VitaInput PUBLIC VITAINPUT_HOST_ONLY=1)
    target_link_libraries(VitaInput PUBLIC m)
    set(VITAINPUT_PC_LIBS "-lm")
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

install(TARGETS VitaInput
    EXPORT VitaInputTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(DIRECTORY include/vitainput DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT VitaInputTargets
    FILE VitaInputTargets.cmake
    NAMESPACE VitaInput::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/VitaInput
)
configure_package_config_file(
    cmake/VitaInputConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/VitaInputConfig.cmake"
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/VitaInput
)
write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/VitaInputConfigVersion.cmake"
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)
install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/VitaInputConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/VitaInputConfigVersion.cmake"
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/VitaInput
)
configure_file(
    cmake/vitainput.pc.in
    "${CMAKE_CURRENT_BINARY_DIR}/vitainput.pc"
    @ONLY
)
install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/vitainput.pc"
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/pkgconfig
)

if(VITAINPUT_BUILD_TESTS AND NOT VITA)
    enable_testing()
    add_executable(test_vitainput tests/test_vitainput.c)
    target_link_libraries(test_vitainput PRIVATE VitaInput)
    add_test(NAME test_vitainput COMMAND test_vitainput)
endif()
