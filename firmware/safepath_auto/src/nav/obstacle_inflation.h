
#ifndef SAFEPATH_OBSTACLE_INFLATION_H
#define SAFEPATH_OBSTACLE_INFLATION_H

#include "occupancy_grid.h"

namespace SafePath {

class ObstacleInflation {

public:

    // Creates a separate planning grid.
    //
    // source = original occupancy map
    // radius = inflation radius in grid cells
    //
    // The original map remains unchanged.
    static OccupancyGrid inflate(
        const OccupancyGrid& source,
        int radius
    );

};

} // namespace SafePath

#endif // SAFEPATH_OBSTACLE_INFLATION_H