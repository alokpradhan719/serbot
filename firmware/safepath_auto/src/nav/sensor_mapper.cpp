
#include "sensor_mapper.h"

#include <cstdlib>

namespace SafePath {

namespace {

// Marks a cell free only if it is not already occupied.
void setFreeUnlessOccupied(
    OccupancyGrid& grid,
    Point point
) {

    if (!grid.inBounds(point)) {
        return;
    }

    // A confirmed obstacle hit has priority
    // over free-space evidence.
    if (grid.getCell(point) != Occupancy::OCCUPIED) {

        grid.setCell(
            point,
            Occupancy::FREE
        );

    }
}

} // namespace


// Start a new sensor scan.
void SensorMapper::beginScan(
    OccupancyGrid& temporaryLayer
) {

    temporaryLayer.clear();

}


// Mark an obstacle as occupied.
void SensorMapper::markObstacle(
    OccupancyGrid& temporaryLayer,
    Point obstacle
) {

    if (temporaryLayer.inBounds(obstacle)) {

        temporaryLayer.setCell(
            obstacle,
            Occupancy::OCCUPIED
        );

    }

}


// Mark a complete ray as free.
void SensorMapper::markFreePath(
    OccupancyGrid& temporaryLayer,
    Point origin,
    Point endpoint
) {

    updateRay(
        temporaryLayer,
        origin,
        endpoint,
        false
    );

}


// Main sensor ray-mapping function.
void SensorMapper::updateRay(
    OccupancyGrid& temporaryLayer,
    Point origin,
    Point endpoint,
    bool validHit
) {

    // Bresenham line algorithm.
    // It traces a straight line between two grid points.

    int x = origin.x;
    int y = origin.y;

    const int dx = std::abs(
        endpoint.x - origin.x
    );

    const int dy = std::abs(
        endpoint.y - origin.y
    );

    const int sx =
        (origin.x < endpoint.x) ? 1 : -1;

    const int sy =
        (origin.y < endpoint.y) ? 1 : -1;

    int error = dx - dy;


    // Trace cells before the endpoint.
    while (
        x != endpoint.x ||
        y != endpoint.y
    ) {

        setFreeUnlessOccupied(
            temporaryLayer,
            Point{x, y}
        );

        const int twiceError = 2 * error;

        if (twiceError > -dy) {

            error -= dy;
            x += sx;

        }

        if (twiceError < dx) {

            error += dx;
            y += sy;

        }

    }


    // Ignore endpoints outside the grid.
    if (!temporaryLayer.inBounds(endpoint)) {
        return;
    }


    // A valid sensor return means an obstacle exists.
    if (validHit) {

        markObstacle(
            temporaryLayer,
            endpoint
        );

    }

    // No valid return means the complete measured ray is free.
    else {

        setFreeUnlessOccupied(
            temporaryLayer,
            endpoint
        );

    }

}

} // namespace SafePath
