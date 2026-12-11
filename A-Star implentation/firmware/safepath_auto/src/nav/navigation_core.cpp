
#include "astar.h"

namespace SafePath {

PathResult calculateRoute(
    const Grid& map,
    Point robotPosition,
    Point destination,
    int robotClearance
) {

    return AStar::findPath(
        map,
        robotPosition,
        destination,
        robotClearance
    );
}

}
