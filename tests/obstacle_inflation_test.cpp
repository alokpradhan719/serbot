
#include "astar.h"
#include "obstacle_inflation.h"
#include "occupancy_to_astar.h"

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

    // Create an 11 x 7 occupancy grid.
    OccupancyGrid map(11, 7, 1.0f);


    // Initially mark every cell FREE.
    for (int y = 0; y < map.getHeight(); ++y) {

        for (int x = 0; x < map.getWidth(); ++x) {

            map.setCell(
                Point{x, y},
                Occupancy::FREE
            );

        }

    }


    // Create two occupied walls.
    for (int x = 0; x < map.getWidth(); ++x) {

        map.setCell(
            Point{x, 2},
            Occupancy::OCCUPIED
        );

        map.setCell(
            Point{x, 4},
            Occupancy::OCCUPIED
        );

    }


    // Define start and goal.
    const Point start{1, 3};

    const Point goal{9, 3};


    // Check path before inflation.
    PathResult before = AStar::findPath(
        OccupancyToAStar::convert(map),
        start,
        goal
    );


    require(
        before.status == NavStatus::SUCCESS,

        "corridor should be traversable before inflation"
    );


    // Inflate obstacles by one cell.
    OccupancyGrid inflated =
        ObstacleInflation::inflate(map, 1);


    // Check path after inflation.
    PathResult after = AStar::findPath(
        OccupancyToAStar::convert(inflated),
        start,
        goal
    );


    require(
        after.status != NavStatus::SUCCESS,

        "inflation should close the narrow corridor"
    );


    // Original map must remain unchanged.
    require(
        map.getCell(Point{5, 3})
            == Occupancy::FREE,

        "source map must remain unchanged"
    );


    // Inflated map must mark corridor occupied.
    require(
        inflated.getCell(Point{5, 3})
            == Occupancy::OCCUPIED,

        "inflated planning map must mark corridor occupied"
    );


    std::cout
        << "PASS: obstacle inflation closes narrow corridor "
        << "without modifying source map\n";


    return EXIT_SUCCESS;

}
