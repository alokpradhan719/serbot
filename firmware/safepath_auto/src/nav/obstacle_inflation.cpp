
#include "obstacle_inflation.h"

#include <algorithm>

namespace SafePath {

OccupancyGrid ObstacleInflation::inflate(
    const OccupancyGrid& source,
    int radius
) {

    // Create a copy of the original map.
    OccupancyGrid inflated = source;

    // Invalid radius: return unchanged copy.
    if (radius < 0) {
        return inflated;
    }

    const int width = source.getWidth();
    const int height = source.getHeight();


    // Examine every cell in the original map.
    for (int y = 0; y < height; ++y) {

        for (int x = 0; x < width; ++x) {

            Point obstacle{x, y};

            // Only occupied cells are inflated.
            if (
                source.getCell(obstacle)
                != Occupancy::OCCUPIED
            ) {

                continue;

            }


            // Calculate inflation boundaries.
            const int minX = std::max(
                0,
                x - radius
            );

            const int maxX = std::min(
                width - 1,
                x + radius
            );

            const int minY = std::max(
                0,
                y - radius
            );

            const int maxY = std::min(
                height - 1,
                y + radius
            );


            // Expand the obstacle around its position.
            for (int ny = minY; ny <= maxY; ++ny) {

                for (int nx = minX; nx <= maxX; ++nx) {

                    inflated.setCell(
                        Point{nx, ny},
                        Occupancy::OCCUPIED
                    );

                }

            }

        }

    }

    // Return the new planning map.
    return inflated;

}

} // namespace SafePath