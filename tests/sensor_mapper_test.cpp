
#include "sensor_mapper.h"

#include <cstdlib>
#include <iostream>

using namespace SafePath;


// Test helper.
static void require(
    bool condition,
    const char* message
) {

    if (!condition) {

        std::cerr << "FAILED: "
                  << message
                  << '\n';

        std::exit(EXIT_FAILURE);

    }

}


int main() {

    // Create saved and temporary maps.
    OccupancyGrid savedMap(10, 5, 1.0f);

    OccupancyGrid liveScan(10, 5, 1.0f);


    // Add an existing obstacle to the saved map.
    savedMap.setCell(
        Point{4, 2},
        Occupancy::OCCUPIED
    );


    // Start a new scan.
    SensorMapper::beginScan(liveScan);


    // Sensor detects an obstacle at (6,2).
    SensorMapper::updateRay(
        liveScan,
        Point{0, 2},
        Point{6, 2},
        true
    );


    // Cells before the obstacle must be FREE.
    for (int x = 0; x < 6; ++x) {

        require(
            liveScan.getCell(Point{x, 2})
                == Occupancy::FREE,

            "cells before a valid hit must be free"
        );

    }


    // The obstacle endpoint must be OCCUPIED.
    require(
        liveScan.getCell(Point{6, 2})
            == Occupancy::OCCUPIED,

        "valid return endpoint must remain occupied"
    );


    // Saved map must remain unchanged.
    require(
        savedMap.getCell(Point{4, 2})
            == Occupancy::OCCUPIED,

        "live scan must not modify saved map"
    );


    // A free ray must not erase an occupied hit.
    SensorMapper::updateRay(
        liveScan,
        Point{8, 2},
        Point{6, 2},
        false
    );


    require(
        liveScan.getCell(Point{6, 2})
            == Occupancy::OCCUPIED,

        "free evidence must not overwrite a hit"
    );


    // Start another scan.
    SensorMapper::beginScan(liveScan);


    require(
        liveScan.getCell(Point{6, 2})
            == Occupancy::UNKNOWN,

        "beginScan must clear temporary layer"
    );


    require(
        savedMap.getCell(Point{4, 2})
            == Occupancy::OCCUPIED,

        "beginScan must leave saved map unchanged"
    );


    // Test a no-return ray.
    SensorMapper::updateRay(
        liveScan,
        Point{0, 1},
        Point{5, 1},
        false
    );


    require(
        liveScan.getCell(Point{5, 1})
            == Occupancy::FREE,

        "no-return endpoint must be free"
    );


    std::cout
        << "PASS: sensor mapper hit handling "
        << "and temporary layer\n";


    return EXIT_SUCCESS;

}
