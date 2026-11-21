#ifndef ROBOT_PATH_H
#define ROBOT_PATH_H

#include <stdint.h>

typedef enum CoordType{
  PATH = 0,
  OBJECT = 1,
  DESTINATION = 2
} CoordType;

typedef struct PathPoint{
    uint8_t x;
    uint8_t y;
    CoordType coordType;
} PathPoint;

#define PATH_CAPACITY 500

extern PathPoint path[PATH_CAPACITY];
extern uint16_t pathLength;

void setPath(PathPoint* new_path, uint16_t new_pathLength);

#endif
