#ifndef SENSOR_MAPPER_H
#define SENSOR_MAPPER_H

#include "occupancy_grid.h"

class SensorMapper {
public:
    static void markObstacle(
        OccupancyGrid& grid,
        int robotX,
        int robotY,
        int obstacleX,
        int obstacleY
    );

    static void markFreePath(
        OccupancyGrid& grid,
        int robotX,
        int robotY,
        int targetX,
        int targetY
    );
};

#endif