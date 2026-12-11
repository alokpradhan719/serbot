#include "route_replanner.h"

namespace SafePath {

PathResult RouteReplanner::replan(
    const OccupancyGrid& map,
    Point currentPosition,
    Point goal,
    int clearanceCells
) {
    // Convert updated occupancy map into A* grid
    Grid grid = OccupancyToAStar::convert(map);

    // Check whether current position is valid
    if (!grid.isFree(currentPosition)) {
        return {
            NavStatus::INVALID_START,
            {},
            0
        };
    }

    // Check whether goal is valid
    if (!grid.isFree(goal)) {
        return {
            NavStatus::INVALID_GOAL,
            {},
            0
        };
    }

    // Calculate a new route
    return AStar::findPath(
        grid,
        currentPosition,
        goal,
        clearanceCells
    );
}

}