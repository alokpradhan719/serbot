
#ifndef NAV_TYPES_H
#define NAV_TYPES_H

#include <vector>
#include <cstdint>

namespace SafePath {

struct Point {
    int x;
    int y;

    bool operator==(const Point& other) const {
        return x == other.x && y == other.y;
    }
};

enum class CellType : uint8_t {
    FREE = 0,
    OCCUPIED = 1
};

enum class NavStatus {
    SUCCESS,
    NO_PATH,
    INVALID_START,
    INVALID_GOAL
};

struct Grid {
    int width;
    int height;
    std::vector<CellType> cells;

    bool inBounds(Point p) const {
        return p.x >= 0 && p.y >= 0 &&
               p.x < width && p.y < height;
    }

    CellType at(Point p) const {
        return cells[p.y * width + p.x];
    }

    bool isFree(Point p) const {
        return inBounds(p) &&
               at(p) == CellType::FREE;
    }
};

struct PathResult {
    NavStatus status;
    std::vector<Point> path;
    int totalCost;
};

}

#endif
