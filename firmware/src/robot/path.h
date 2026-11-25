#ifndef ROBOT_PATH_H
#define ROBOT_PATH_H

#include <stdbool.h>
#include <stdint.h>

typedef enum CoordType{
  PATH = 0,
  OBJECT = 1,
  DESTINATION = 2
} CoordType;

typedef struct PathPoint{
    float xCm;
    float yCm;
    float headingRad;
    CoordType coordType;
} PathPoint;

#define PATH_CAPACITY 500

void setPath(const PathPoint* new_path, uint16_t new_pathLength);
uint16_t getPathLength(void);
bool getPathPoint(uint16_t index, PathPoint* point);

#endif
