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
    static void G404();
    static void G402();
  private:
    //G401
    static bool errorDescribed;
    static void gcode_G40_CCF(float xPos, float yPos, float speed, int iter, float dXT0, float dYT0, float dXT1, float dYT1);
    static void gcode_G404_CCF(float lPos, float hPos, uint8_t iterations);
    static bool gcode_G402_CCF(float xPos, float yPos, uint8_t iterations, uint8_t mode);
    static bool piezo_testing_movements_optimized(float xPosLeft, float yPosLeft, float xPosRight, float yPosRight, AxisEnum currentAxis, float points[], bool* success, bool rightTool);
    static bool rabbit_axis(float xPos, float yPos, AxisEnum currentAxis, float* x, uint8_t iterations, uint8_t tool, float* anglesDec, float* xHolePositionT0, float* yHolePositionT0, uint8_t mode);
    static bool hole_finder(float xPos, float yPos, AxisEnum currentAxis, uint8_t iterations, float* lastZ0, float jumpDist, uint8_t mode);
    static bool classic_axis_movements(float xPos, float yPos, AxisEnum currentAxis, float points[], bool* success, uint8_t tool);
    static void holeFinderAndSquareDetector(float centerXPos, float centerYPos, uint8_t iterations, uint8_t tool);
    static bool hole_detector(float centerXPos, float centerYPos, uint8_t iterations, uint8_t tool, float rightDispl, float* xPosEdge, float* yPosEdge, float* zPosEdge);
    static bool rabbit_hole_detector(float centerXPos, float centerYPos, uint8_t iterations, uint8_t tool, float rightDispl, float* xPosEdge, float* yPosEdge, float* zPosEdge, float* lastZ0, uint8_t mode);
    static void squareDetector(float rightDispl, float xPosEdge, float yPosEdge, float zPosEdge);
    static bool invisible_touch(float xPos, float yPos, AxisEnum axi, float displ);
    static bool bedSafetyMovement();
    static void isSquareMovements(float points[4], float dims[3], uint8_t index, uint8_t rightDispl, bool* isSquare, float squareTolerance);
};

extern GcodeSuite gcode;

#endif