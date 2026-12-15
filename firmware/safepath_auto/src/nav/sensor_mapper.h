
#ifndef SAFEPATH_SENSOR_MAPPER_H
#define SAFEPATH_SENSOR_MAPPER_H

#include "occupancy_grid.h"

namespace SafePath {

// Maps live sensor observations into a temporary occupancy layer.
// The saved map is never modified directly.
class SensorMapper {

public:

    // Clears the temporary scan layer before a new scan.
    static void beginScan(
        OccupancyGrid& temporaryLayer
    );

    // Traces a sensor ray.
    //
    // validHit = true:
    // Cells before endpoint become FREE.
    // Endpoint becomes OCCUPIED.
    //
    // validHit = false:
    // Complete ray becomes FREE.
    static void updateRay(
        OccupancyGrid& temporaryLayer,
        Point origin,
        Point endpoint,
        bool validHit
    );

    // Marks a detected obstacle.
    static void markObstacle(
        OccupancyGrid& temporaryLayer,
        Point obstacle
    );

    // Marks a free path when no obstacle is detected.
    static void markFreePath(
        OccupancyGrid& temporaryLayer,
        Point origin,
        Point endpoint
    );

};

} // namespace SafePath

#endif // SAFEPATH_SENSOR_MAPPER_H
