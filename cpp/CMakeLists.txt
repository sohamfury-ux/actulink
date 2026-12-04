cmake_minimum_required(VERSION 3.16)
project(actulink VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(Threads REQUIRED)

add_library(actulink STATIC src/bus.cpp src/sim_transport.cpp)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_sources(actulink PRIVATE src/socketcan_transport.cpp)
endif()
set_target_properties(actulink PROPERTIES POSITION_INDEPENDENT_CODE ON)  # linkable into ROS 2 plugins
target_include_directories(actulink PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(actulink PUBLIC Threads::Threads)
if(NOT MSVC)
  target_compile_options(actulink PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(actulink_demo examples/demo.cpp)
target_link_libraries(actulink_demo PRIVATE actulink)

include(CTest)
if(BUILD_TESTING)
  add_executable(test_bus tests/test_bus.cpp)
  target_link_libraries(test_bus PRIVATE actulink)
  add_test(NAME test_bus COMMAND test_bus)
endif()

install(TARGETS actulink EXPORT actulinkTargets ARCHIVE DESTINATION lib)
install(TARGETS actulink_demo RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT actulinkTargets NAMESPACE actulink:: DESTINATION lib/cmake/actulink)
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/actulinkConfig.cmake
  "include(CMakeFindDependencyMacro)\nfind_dependency(Threads)\ninclude(\${CMAKE_CURRENT_LIST_DIR}/actulinkTargets.cmake)\n")
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/actulinkConfig.cmake DESTINATION lib/cmake/actulink)
