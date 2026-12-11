
#include <iostream>

#include "nav/occupancy_grid.h"
#include "nav/occupancy_to_astar.h"
#include "nav/astar.h"

using namespace SafePath;

int main() {

    std::cout << "Starting Occupancy Grid + A* Integration Test\n";

    // Step 1: Create an 8x8 occupancy grid
    OccupancyGrid occupancyGrid(8, 8, 1.0f);

    // Step 2: Mark all cells as free
    for (int y = 0; y < 8; y++) {
        for (int x = 0; x < 8; x++) {
            occupancyGrid.setCell(
                Point{x, y},
                Occupancy::FREE
            );
        }
    }

    // Step 3: Place an obstacle
    occupancyGrid.setCell(
        Point{3, 3},
        Occupancy::OCCUPIED
    );

    // Step 4: Convert occupancy grid into A* grid
    Grid astarGrid = OccupancyToAStar::convert(occupancyGrid);

    // Step 5: Define start and goal
    Point start{0, 0};
    Point goal{7, 7};

    // Step 6: Run A* pathfinding
    PathResult result = AStar::findPath(
        astarGrid,
        start,
        goal
    );

    // Step 7: Check the result
    if (result.status != NavStatus::SUCCESS) {
        std::cout << "FAILED: No path found!\n";
        return 1;
    }

    std::cout << "\nSUCCESS: Path found!\n";
    std::cout << "Path length: " << result.path.size() << "\n";
    std::cout << "Total cost: " << result.totalCost << "\n";

    // Step 8: Verify obstacle avoidance
    for (const Point& point : result.path) {

        if (point == Point{3, 3}) {
            std::cout << "FAILED: Path crosses obstacle!\n";
            return 1;
        }
    }

    std::cout << "SUCCESS: Obstacle avoided!\n";
    std::cout << "\nALL INTEGRATION TESTS PASSED!\n";

    return 0;
}