cmake_minimum_required(VERSION 3.20...3.30)
project(CADacomb)

option(CADACOMB_BUILD_RENDER "Build CADacombRender rendering helper module" ON)
option(CADACOMB_BUILD_TESTS "Build test executables" ON)

include(CMakePackageConfigHelpers)
include(GNUInstallDirs)

add_subdirectory(CADacomb)

if(CADACOMB_BUILD_RENDER)
    add_subdirectory(CADacombRender)
endif()

install(EXPORT CADacombTargets
    FILE CADacombTargets.cmake
    NAMESPACE CADacomb::
    DESTINATION share/CADacomb
)

configure_package_config_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/CADacombConfig.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/CADacombConfig.cmake"
    INSTALL_DESTINATION share/CADacomb
)

write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/CADacombConfigVersion.cmake"
    VERSION 0.0.1
    COMPATIBILITY SameMajorVersion
)

install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/CADacombConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/CADacombConfigVersion.cmake"
    DESTINATION share/CADacomb
)

set_property(GLOBAL PROPERTY USE_FOLDERS ON)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set_property(GLOBAL PROPERTY PREDEFINED_TARGETS_FOLDER "CMake")
endif()

if(NOT DEFINED CADACOMB_FOLDER_PREFIX)
    set(CADACOMB_FOLDER_PREFIX "")
endif()
if(NOT DEFINED CADACOMB_TESTS_FOLDER)
    set(CADACOMB_TESTS_FOLDER "Tests")
endif()

foreach(_cadacomb_target CADacomb CADacombRender)
    if(TARGET ${_cadacomb_target} AND CADACOMB_FOLDER_PREFIX)
        set_property(TARGET ${_cadacomb_target} PROPERTY FOLDER "${CADACOMB_FOLDER_PREFIX}")
    endif()
endforeach()

foreach(_cadacomb_test_target CADacombTest CADacombRenderTest)
    if(TARGET ${_cadacomb_test_target})
        set_property(TARGET ${_cadacomb_test_target} PROPERTY FOLDER "${CADACOMB_TESTS_FOLDER}")
    endif()
endforeach()

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    foreach(_ctest_target Continuous Experimental Nightly NightlyMemoryCheck)
        if(TARGET ${_ctest_target})
            set_property(TARGET ${_ctest_target} PROPERTY FOLDER "CMake/CTest")
        endif()
    endforeach()
    if(CADACOMB_BUILD_TESTS)
        set_property(DIRECTORY PROPERTY VS_STARTUP_PROJECT CADacombTest)
    endif()
endif()
