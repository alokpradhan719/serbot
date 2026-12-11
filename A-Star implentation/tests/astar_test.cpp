
#include "../firmware/safepath_auto/src/nav/astar.h"

#include <iostream>
#include <cassert>

using namespace SafePath;

Grid createTestGrid() {

    Grid grid;
    grid.width = 8;
    grid.height = 8;

    grid.cells.assign(
        grid.width * grid.height,
        CellType::FREE
    );

    return grid;
}

int main() {

    // TEST 1: Basic path
    {
        Grid grid = createTestGrid();

        PathResult result = AStar::findPath(
            grid,
            {0, 0},
            {7, 7}
        );

        assert(result.status == NavStatus::SUCCESS);
        assert(result.totalCost == 14);

        std::cout << "TEST 1 PASSED: Basic path\n";
    }

    // TEST 2: Obstacle avoidance
    {
        Grid grid = createTestGrid();

        for (int y = 0; y < 7; y++) {
            grid.cells[y * grid.width + 3] =
                CellType::OCCUPIED;
        }

        PathResult result = AStar::findPath(
            grid,
            {0, 0},
            {7, 0}
        );

        assert(result.status == NavStatus::SUCCESS);

        for (const Point& p : result.path) {
            assert(grid.isFree(p));
        }

        std::cout << "TEST 2 PASSED: Obstacle avoidance\n";
    }

    // TEST 3: No possible path
    {
        Grid grid = createTestGrid();

        for (int y = 0; y < grid.height; y++) {
            grid.cells[y * grid.width + 3] =
                CellType::OCCUPIED;
        }

        PathResult result = AStar::findPath(
            grid,
            {0, 0},
            {7, 0}
        );

        assert(result.status == NavStatus::NO_PATH);

        std::cout << "TEST 3 PASSED: No path\n";
    }

    // TEST 4: Occupied goal
    {
        Grid grid = createTestGrid();

        grid.cells[7] = CellType::OCCUPIED;

        PathResult result = AStar::findPath(
            grid,
            {0, 0},
            {7, 0}
        );

        assert(result.status == NavStatus::INVALID_GOAL);

        std::cout << "TEST 4 PASSED: Occupied goal\n";
    }

    // TEST 5: Invalid start
    {
        Grid grid = createTestGrid();

        PathResult result = AStar::findPath(
            grid,
            {-1, 0},
            {7, 7}
        );

        assert(result.status == NavStatus::INVALID_START);

        std::cout << "TEST 5 PASSED: Invalid start\n";
    }

    std::cout << "\nALL TESTS PASSED\n";

    return 0;
}
