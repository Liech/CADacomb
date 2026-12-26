cmake_minimum_required(VERSION 3.20...3.30)

project(CADacomb)

find_package(glm REQUIRED)
find_package(Stb REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(smlib CONFIG REQUIRED)
find_package(Jolt CONFIG REQUIRED)
find_package(ufbx CONFIG REQUIRED)
find_package(miniz CONFIG REQUIRED)
find_package(OpenMP)
if(NOT TARGET Polyglot::Polyglot)
    find_package(Polyglot CONFIG REQUIRED)
endif()

file(GLOB_RECURSE ALL_FILES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/Source/CADacomb/*.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/Source/CADacomb/*.cpp"
)
list(REMOVE_ITEM ALL_FILES "${CMAKE_CURRENT_SOURCE_DIR}/Source/CADacomb/testMain.cpp")
source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}/Source/CADacomb" PREFIX "Source" FILES ${ALL_FILES})

add_library(CADacomb ${ALL_FILES})
add_library(CADacomb::CADacomb ALIAS CADacomb)
set_property(TARGET CADacomb PROPERTY CXX_STANDARD 20)

# JoltPhysics is built without RTTI (-fno-rtti); match that on files subclassing JPH types.
if(NOT MSVC)
    set_source_files_properties(
        "${CMAKE_CURRENT_SOURCE_DIR}/Source/CADacomb/Simulation/Physics/Jolt/SVOShapeJ.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/Source/CADacomb/Simulation/Physics/Jolt/Shape/PhysicsMaterialJ.cpp"
        PROPERTIES COMPILE_OPTIONS "-fno-rtti"
    )
endif()

target_link_libraries(CADacomb PUBLIC 
    glm::glm
    nlohmann_json::nlohmann_json
    smlib::sm_api
    smlib::smlib
    Jolt::Jolt
    ufbx::ufbx
    Polyglot::Polyglot
    miniz::miniz
)

if(OpenMP_CXX_FOUND)
    target_link_libraries(CADacomb PUBLIC OpenMP::OpenMP_CXX)
endif()

target_include_directories(CADacomb
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/Source>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${Stb_INCLUDE_DIR}
)

install(TARGETS CADacomb
    EXPORT CADacombTargets
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include
)

install(DIRECTORY Source/ DESTINATION include
    FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp"
)

if(CADACOMB_BUILD_TESTS)
    find_package(Catch2 REQUIRED)

    set(Test_Source_Files
        "${CMAKE_CURRENT_SOURCE_DIR}/Source/CADacomb/testMain.cpp"
        ${ALL_FILES}
    )
    add_executable(CADacombTest ${Test_Source_Files})
    set_property(TARGET CADacombTest PROPERTY CXX_STANDARD 20)
    if(MSVC)
        target_sources(CADacombTest PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/utf8.manifest")
    endif()
    target_link_libraries(CADacombTest PUBLIC 
        Catch2::Catch2
        glm::glm
        nlohmann_json::nlohmann_json
        smlib::sm_api
        smlib::smlib
        Jolt::Jolt
        ufbx::ufbx
        Polyglot::Polyglot
        miniz::miniz
    )
    if(OpenMP_CXX_FOUND)
        target_link_libraries(CADacombTest PUBLIC OpenMP::OpenMP_CXX)
    endif()
    target_include_directories(CADacombTest
        PUBLIC
            ${CMAKE_CURRENT_SOURCE_DIR}/Source
        PRIVATE
            ${Stb_INCLUDE_DIR}
    )
    set_property(TARGET CADacombTest PROPERTY COMPILE_DEFINITIONS ISTESTPROJECT=1)

    include(CTest)
    include(Catch)
    catch_discover_tests(CADacombTest)
endif()
