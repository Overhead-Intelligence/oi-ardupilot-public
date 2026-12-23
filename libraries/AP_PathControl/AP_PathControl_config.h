#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#ifndef AP_PATHCONTROL_ENABLED
#define AP_PATHCONTROL_ENABLED (HAL_PROGRAM_SIZE_LIMIT_KB > 1024)
#endif
