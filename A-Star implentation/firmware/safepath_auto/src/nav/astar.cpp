
#include "astar.h"

#include <queue>
#include <vector>
#include <algorithm>
#include <limits>
#include <cmath>

namespace SafePath {

struct Node {
    Point position;
    int g;
    int h;

    int f() const {
        return g + h;
    }
};

struct CompareNode {
    bool operator()(const Node& a,
                    const Node& b) const {
        return a.f() > b.f();
    }
};

static int heuristic(Point a, Point b) {
    return std::abs(a.x - b.x) +
           std::abs(a.y - b.y);
}

// Check whether the robot has enough
// free space around a grid cell.
static bool hasClearance(
    const Grid& grid,
    Point p,
    int radius
) {
    for (int dy = -radius; dy <= radius; dy++) {
        for (int dx = -radius; dx <= radius; dx++) {

            Point check{p.x + dx, p.y + dy};

            if (!grid.isFree(check)) {
                return false;
            }
        }
    }

    return true;
}

PathResult AStar::findPath(
    const Grid& grid,
    Point start,
    Point goal,
    int clearanceCells
) {

    PathResult result{
        NavStatus::NO_PATH, {}, 0
    };

    if (clearanceCells < 0) {
        return result;
    }

    if (!grid.inBounds(start) ||
        !hasClearance(grid, start, clearanceCells)) {

        result.status = NavStatus::INVALID_START;
        return result;
    }

    if (!grid.inBounds(goal) ||
        !hasClearance(grid, goal, clearanceCells)) {

        result.status = NavStatus::INVALID_GOAL;
        return result;
    }

    const int total = grid.width * grid.height;
    const int INF = std::numeric_limits<int>::max();

    std::vector<int> gScore(total, INF);
    std::vector<int> parent(total, -1);
    std::vector<bool> closed(total, false);

    auto index = [&](Point p) {
        return p.y * grid.width + p.x;
    };

    std::priority_queue<
        Node,
        std::vector<Node>,
        CompareNode
    > open;

    gScore[index(start)] = 0;

    open.push({
        start,
        0,
        heuristic(start, goal)
    });

    const Point directions[4] = {
        {0, -1},
        {0, 1},
        {-1, 0},
        {1, 0}
    };

    while (!open.empty()) {

        Node current = open.top();
        open.pop();

        int currentIndex = index(current.position);

        if (closed[currentIndex]) {
            continue;
        }

        closed[currentIndex] = true;

        if (current.position == goal) {

            int i = index(goal);

            while (i != -1) {

                result.path.push_back({
                    i % grid.width,
                    i / grid.width
                });

                i = parent[i];
            }

            std::reverse(
                result.path.begin(),
                result.path.end()
            );

            result.status = NavStatus::SUCCESS;
            result.totalCost = gScore[index(goal)];

            return result;
        }

        for (const Point& direction : directions) {

            Point next{
                current.position.x + direction.x,
                current.position.y + direction.y
            };

            if (!hasClearance(grid, next, clearanceCells)) {
                continue;
            }

            int nextIndex = index(next);

            if (closed[nextIndex]) {
                continue;
            }

            int tentativeG = gScore[currentIndex] + 1;

            if (tentativeG < gScore[nextIndex]) {

                gScore[nextIndex] = tentativeG;
                parent[nextIndex] = currentIndex;

                open.push({
                    next,
                    tentativeG,
                    heuristic(next, goal)
                });
            }
        }
    }

    result.status = NavStatus::NO_PATH;

    return result;
}

}
