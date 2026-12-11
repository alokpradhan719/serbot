#include "sensor_mapper.h"
#include <cstdlib>

void SensorMapper::markObstacle(
    OccupancyGrid& grid,
    int robotX,
    int robotY,
    int obstacleX,
    int obstacleY
) {
    if (grid.inBounds(obstacleX, obstacleY)) {
        grid.setCell(obstacleX, obstacleY, Occupancy::OCCUPIED);
    }
}

void SensorMapper::markFreePath(
    OccupancyGrid& grid,
    int robotX,
    int robotY,
    int targetX,
    int targetY
) {
    int dx = abs(targetX - robotX);
    int dy = abs(targetY - robotY);

    int sx = (robotX < targetX) ? 1 : -1;
    int sy = (robotY < targetY) ? 1 : -1;

    int error = dx - dy;

    while (true) {
        if (grid.inBounds(robotX, robotY)) {
            grid.setCell(robotX, robotY, Occupancy::FREE);
        }

        if (robotX == targetX && robotY == targetY) {
            break;
        }

        int e2 = 2 * error;

        if (e2 > -dy) {
            error -= dy;
            robotX += sx;
        }

        if (e2 < dx) {
            error += dx;
            robotY += sy;
        }
    }
}