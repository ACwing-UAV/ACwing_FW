# Plain CMake, no ROS: cmake -B build && cmake --build build. In the workspace colcon builds it as the others.
cmake_minimum_required(VERSION 3.20)
project(acwing_cpp VERSION 0.1.0 LANGUAGES CXX)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
include(CTest)
find_package(Threads REQUIRED)

# the frames are those of the firmware: one definition for both
set(PROTO "${CMAKE_CURRENT_SOURCE_DIR}/../../../00 - FC_FW/App/telemetry")

add_library(acwing_cpp STATIC src/drone.cpp src/serial.cpp)
add_library(acwing_cpp::acwing_cpp ALIAS acwing_cpp)
target_compile_features(acwing_cpp PUBLIC cxx_std_17)
target_compile_options(acwing_cpp PRIVATE -Wall -Wextra)
set_target_properties(acwing_cpp PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(acwing_cpp PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include> PRIVATE "${PROTO}")
target_link_libraries(acwing_cpp PUBLIC Threads::Threads)

add_executable(square examples/square.cpp)
target_link_libraries(square PRIVATE acwing_cpp)

if(BUILD_TESTING)
  add_executable(test_acwing_cpp test/test_acwing_cpp.cpp)
  target_link_libraries(test_acwing_cpp PRIVATE acwing_cpp util)
  add_test(NAME acwing_cpp COMMAND test_acwing_cpp)
endif()

install(TARGETS acwing_cpp EXPORT acwing_cppTargets ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(TARGETS square RUNTIME DESTINATION ${CMAKE_INSTALL_LIBDIR}/acwing_cpp)
install(DIRECTORY include/ DESTINATION include)
install(FILES package.xml DESTINATION share/acwing_cpp)
install(EXPORT acwing_cppTargets NAMESPACE acwing_cpp:: DESTINATION share/acwing_cpp/cmake)
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/acwing_cppConfig.cmake" "include(CMakeFindDependencyMacro)\nfind_dependency(Threads)\ninclude(\"\${CMAKE_CURRENT_LIST_DIR}/acwing_cppTargets.cmake\")\n")
write_basic_package_version_file("${CMAKE_CURRENT_BINARY_DIR}/acwing_cppConfigVersion.cmake" COMPATIBILITY SameMinorVersion)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/acwing_cppConfig.cmake" "${CMAKE_CURRENT_BINARY_DIR}/acwing_cppConfigVersion.cmake" DESTINATION share/acwing_cpp/cmake)
