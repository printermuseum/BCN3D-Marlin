/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2020 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * Based on Sprinter and grbl.
 * Copyright (c) 2011 Camiel Gubbels / Erik van der Zalm
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 */
#ifndef GCODE_H
#define GCODE_H


#pragma once

/**
 * gcode.h - Temporary container for all gcode handlers
 */

/**
 * -----------------
 * G-Codes in Marlin
 * -----------------
 *
 * Helpful G-code references:
 *  - https://marlinfw.org/meta/gcode
 *  - https://reprap.org/wiki/G-code
 *  - https://linuxcnc.org/docs/html/gcode.html
 *
 * Help to document Marlin's G-codes online:
 *  - https://github.com/MarlinFirmware/MarlinDocumentation
 *
 * -----------------
 *
 * "G" Codes
 *
 * G401 - ...
 *
 * "M" Codes
 *
 * "T" Codes
 *
 */

#include "../parser.h"
#include "../planner.h"
#include "../endstops.h"

class GcodeSuite {
  public: 
    static void G401();
  private:
    //G401
    static double** gcode_G40_CCF(float xPos, float yPos, float speed, int iter, float dXT0, float dYT0, float dXT1, float dYT1);
    static bool piezo_testing_movements_optimized(double xPosLeft, double yPosLeft, double xPosRight, double yPosRight, AxisEnum currentAxis, double* points, bool* success, bool rightTool);
    static bool bedSafetyMovement();
    static void deleteArr(double **arr);
};

extern GcodeSuite gcode;

#endif