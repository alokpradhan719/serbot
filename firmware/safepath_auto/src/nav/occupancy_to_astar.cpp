
#include "occupancy_to_astar.h"

namespace SafePath {

Grid OccupancyToAStar::convert(
    const OccupancyGrid& occupancyGrid
) {
    Grid grid;

    grid.width = occupancyGrid.getWidth();
    grid.height = occupancyGrid.getHeight();

    grid.cells.resize(
        grid.width * grid.height,
        CellType::OCCUPIED
    );

    for (int y = 0; y < grid.height; y++) {
        for (int x = 0; x < grid.width; x++) {

            Point position{x, y};

            Occupancy cell = occupancyGrid.getCell(position);

            if (cell == Occupancy::FREE) {
                grid.cells[y * grid.width + x] = CellType::FREE;
            } else {
                grid.cells[y * grid.width + x] = CellType::OCCUPIED;
            }
        }
    }

    return grid;
}

}