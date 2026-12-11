#ifndef OBSTACLE_INFLATION_H
#define OBSTACLE_INFLATION_H

#include "occupancy_grid.h"

class ObstacleInflation {
public:
    static void inflate(
        OccupancyGrid& grid,
        int radius
    );
};

#endif