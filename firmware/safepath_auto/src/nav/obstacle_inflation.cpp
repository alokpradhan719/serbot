#include "obstacle_inflation.h"
#include <cstdlib>

void ObstacleInflation::inflate(
    OccupancyGrid& grid,
    int radius
) {
    if (radius < 0) {
        return;
    }

    OccupancyGrid original = grid;

    for (int y = 0; y < original.getHeight(); y++) {
        for (int x = 0; x < original.getWidth(); x++) {

            if (original.getCell(x, y) != Occupancy::OCCUPIED) {
                continue;
            }

            for (int dy = -radius; dy <= radius; dy++) {
                for (int dx = -radius; dx <= radius; dx++) {

                    int nx = x + dx;
                    int ny = y + dy;

                    if (grid.inBounds(nx, ny)) {
                        grid.setCell(
                            nx,
                            ny,
                            Occupancy::OCCUPIED
                        );
                    }
                }
            }
        }
    }
}