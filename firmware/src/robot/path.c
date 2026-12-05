/* Storage for the active route of waypoints. */
#include <stddef.h>

#include <robot/path.h>

static GoToCommand path[PATH_CAPACITY];
static uint16_t pathLength = 0;

void
setPath(const GoToCommand *new_path, uint16_t new_pathLength) {
    if (new_pathLength > PATH_CAPACITY || (new_pathLength > 0 && new_path == NULL)) {
        return;
    }

    pathLength = 0;
    for (uint16_t i = 0; i < new_pathLength; i++) {
        path[i] = new_path[i];
    }
    pathLength = new_pathLength;
}

uint16_t
getPathLength(void) {
    return pathLength;
}

bool
getPathPoint(uint16_t index, GoToCommand *point) {
    if (index >= pathLength || point == NULL) {
        return false;
    }

    *point = path[index];
    return true;
}
