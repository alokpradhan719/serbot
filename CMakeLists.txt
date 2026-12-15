
cmake_minimum_required(VERSION 3.16)

project(SafePathNavigation LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(CTest)

set(SAFEPATH_NAV_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/firmware/safepath_auto/src/nav"
)

add_library(safepath_navigation STATIC
    "${SAFEPATH_NAV_DIR}/astar.cpp"
    "${SAFEPATH_NAV_DIR}/navigation_core.cpp"
    "${SAFEPATH_NAV_DIR}/occupancy_grid.cpp"
    "${SAFEPATH_NAV_DIR}/occupancy_to_astar.cpp"
    "${SAFEPATH_NAV_DIR}/route_replanner.cpp"
    "${SAFEPATH_NAV_DIR}/sensor_mapper.cpp"
    "${SAFEPATH_NAV_DIR}/obstacle_inflation.cpp"
)

target_include_directories(safepath_navigation PUBLIC
    "${SAFEPATH_NAV_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/firmware/safepath_auto/src"
)

if(MSVC)
    target_compile_options(safepath_navigation PRIVATE /W4)
else()
    target_compile_options(safepath_navigation PRIVATE
        -Wall -Wextra -Wpedantic
    )
endif()

function(add_safepath_test target source)

    add_executable(${target} "${source}")

    target_link_libraries(${target}
        PRIVATE safepath_navigation
    )

    add_test(
        NAME ${target}
        COMMAND ${target}
    )

endfunction()

if(BUILD_TESTING)

    add_safepath_test(
        astar_test
        tests/astar_test.cpp
    )

    add_safepath_test(
        occupancy_astar_test
        tests/occupancy_astar_test.cpp
    )

    add_safepath_test(
        route_replanner_test
        tests/route_replanner_test.cpp
    )

    add_safepath_test(
        sensor_mapper_test
        tests/sensor_mapper_test.cpp
    )

    add_safepath_test(
        obstacle_inflation_test
        tests/obstacle_inflation_test.cpp
    )

endif()
