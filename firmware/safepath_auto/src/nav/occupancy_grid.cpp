
#include "occupancy_grid.h"

namespace SafePath {

OccupancyGrid::OccupancyGrid(
    int w,
    int h,
    float size
) :
    width(w),
    height(h),
    cellSize(size),
    cells(w * h, Occupancy::UNKNOWN)
{
}

bool OccupancyGrid::inBounds(Point p) const {

    return p.x >= 0 &&
           p.y >= 0 &&
           p.x < width &&
           p.y < height;
}

Occupancy OccupancyGrid::getCell(Point p) const {

    if (!inBounds(p)) {
        return Occupancy::UNKNOWN;
    }

    return cells[p.y * width + p.x];
}

void OccupancyGrid::setCell(
    Point p,
    Occupancy value
) {

    if (!inBounds(p)) {
        return;
    }

    cells[p.y * width + p.x] = value;
}

void OccupancyGrid::clear() {

    for (auto& cell : cells) {
        cell = Occupancy::UNKNOWN;
    }
}

int OccupancyGrid::getWidth() const {
    return width;
}

int OccupancyGrid::getHeight() const {
    return height;
}

float OccupancyGrid::getCellSize() const {
    return cellSize;
}

}
