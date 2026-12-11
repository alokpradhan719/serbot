
#include <iostream>

#include "nav/route_replanner.h"

using namespace SafePath;

int main() {

    std::cout << "Starting Route Replanning Test\n";

    // Create an 8x8 map
    OccupancyGrid map(8, 8, 1.0f);

    // Mark all cells as free
    for (int y = 0; y < 8; y++) {
        for (int x = 0; x < 8; x++) {
            map.setCell(Point{x, y}, Occupancy::FREE);
        }
    }

    Point start{0, 0};
    Point goal{7, 7};

    // Calculate original route
    PathResult original = RouteReplanner::replan(
        map, start, goal
    );

    if (original.status != NavStatus::SUCCESS) {
        std::cout << "FAILED: Original route not found\n";
        return 1;
    }

    std::cout << "SUCCESS: Original route found\n";

    // Place an obstacle on the original route
    Point newObstacle = original.path[original.path.size() / 2];

    map.setCell(newObstacle, Occupancy::OCCUPIED);

    std::cout << "New obstacle detected at ("
              << newObstacle.x << ", "
              << newObstacle.y << ")\n";

    // Calculate replacement route
    PathResult updated = RouteReplanner::replan(
        map, start, goal
    );

    if (updated.status != NavStatus::SUCCESS) {
        std::cout << "FAILED: New route not found\n";
        return 1;
    }

    // Verify new route avoids the obstacle
    for (const Point& p : updated.path) {
        if (p == newObstacle) {
            std::cout << "FAILED: New route crosses obstacle\n";
            return 1;
        }
    }

    std::cout << "SUCCESS: New route found\n";
    std::cout << "SUCCESS: New obstacle avoided\n";
    std::cout << "New path length: "
              << updated.path.size() << "\n";

    std::cout << "\nALL ROUTE REPLANNING TESTS PASSED!\n";

    return 0;
}
