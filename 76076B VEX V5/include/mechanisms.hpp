#pragma once
#include "main.h"

// Claw control, split out of opcontrol.cpp. The lift lives elsewhere - this
// file is just the two claw pistons (claw_piston and flip_piston, both
// defined in main.cpp alongside the rest of the hardware).
void run_claw(pros::Controller &master);
