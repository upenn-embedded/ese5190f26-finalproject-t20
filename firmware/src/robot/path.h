/* Route waypoint types and access to the stored route. */
#ifndef ROBOT_PATH_H
#define ROBOT_PATH_H

#include <stdbool.h>
#include <stdint.h>

typedef enum EventType { EVENT_NONE = 0, EVENT_CAPTURE = 1, EVENT_RELEASE = 2 } EventType;

typedef struct GoToCommand {
    float xCm;
    float yCm;
    EventType eventType;
} GoToCommand;

/* The active goal reported in pose telemetry. */
typedef struct PathPoint {
    float xCm;
    float yCm;
    float headingRad;
} PathPoint;

#define PATH_CAPACITY 500

void setPath(const GoToCommand *new_path, uint16_t new_pathLength);
uint16_t getPathLength(void);
bool getPathPoint(uint16_t index, GoToCommand *point);

#endif
