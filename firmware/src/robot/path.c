#include <robot/path.h>

PathPoint path[PATH_CAPACITY];
uint16_t pathLength = 0;

void setPath(PathPoint* new_path, uint16_t new_pathLength){
    if (new_pathLength > PATH_CAPACITY) {
        return;
    }

    pathLength = 0;
    for (uint16_t i = 0; i < new_pathLength; i++) {
        path[i] = new_path[i];
    }
    pathLength = new_pathLength;
}
