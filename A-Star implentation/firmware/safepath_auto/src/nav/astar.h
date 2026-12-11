
#ifndef ASTAR_H
#define ASTAR_H

#include "nav_types.h"

namespace SafePath {

class AStar {
public:

    static PathResult findPath(
        const Grid& grid,
        Point start,
        Point goal,
        int clearanceCells = 0
    );

};

}

#endif
