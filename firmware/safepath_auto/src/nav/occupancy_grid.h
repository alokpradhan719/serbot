
#ifndef OCCUPANCY_GRID_H
#define OCCUPANCY_GRID_H

#include "nav_types.h"
#include <vector>
#include <cstdint>

namespace SafePath {

enum class Occupancy : uint8_t {
    UNKNOWN = 0,
    FREE = 1,
    OCCUPIED = 2
};

class OccupancyGrid {
private:
    int width;
    int height;
    float cellSize;
    std::vector<Occupancy> cells;

public:
    OccupancyGrid(int w, int h, float size);

    bool inBounds(Point p) const;

    Occupancy getCell(Point p) const;

    void setCell(Point p, Occupancy value);

    void clear();

    int getWidth() const;

    int getHeight() const;

    float getCellSize() const;
};

}

#endif
