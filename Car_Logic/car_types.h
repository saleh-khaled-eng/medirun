// Types used in function headers. They live in a .h file because Arduino puts its
// automatic function prototypes above the code of the .ino file.
#pragma once
#include <stdint.h>
#include <MediRun_inferencing.h>

// what the car is doing (shown on the dashboard)
enum CarState { ST_WAIT0, ST_READY, ST_SEARCH, ST_DOOR, ST_FOUND, ST_WRONG, ST_HOME, ST_OBSTACLE, ST_TURN };

// commands from the remote or the web page (sent through one queue to the drive task)
enum Cmd : uint8_t { CMD_START, CMD_SHAPE1, CMD_SHAPE2, CMD_SHAPE3, CMD_POWER };

enum LedMode { LED_OFF, LED_BLINK_WHITE, LED_CHASE_WHITE, LED_BLUE, LED_GREEN, LED_RED, LED_RED_FLASH };

enum Sound : uint8_t { SND_READY, SND_NEW_TARGET, SND_FOUND, SND_WRONG, SND_OBSTACLE, SND_HOME };

enum RunEnd  { RUN_FOUND, RUN_HOME };                  // how a drive along the line ended
enum DoorEnd { DOOR_FOUND, DOOR_NOT, DOOR_HOME };      // how a door check ended
enum SideEnd { SIDE_FOUND, SIDE_NOT, SIDE_HOME };      // how looking at one side ended

// one model result
struct AiResult {
  float score[EI_CLASSIFIER_LABEL_COUNT];
  uint32_t seq;       // counts up with every new result
  uint32_t frameMs;   // when the picture was taken
  int ms;             // model time
};
