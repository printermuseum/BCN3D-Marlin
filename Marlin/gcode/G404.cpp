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

#include "../Marlin.h"
#include "gcode.h"
#include "printerStats.h"
#include "math.h"

/**
 * G404: 
 *
 * Parameters
 *
 *  None  Home to all axes with no parameters.
 *        With QUICK_HOME enabled XY will home together, then Z.
 *
 *  L<bool>   Force leveling state ON (if possible) or OFF after homing (Requires RESTORE_LEVELING_AFTER_G28 or ENABLE_LEVELING_AFTER_G28)
 *  O         Home only if the position is not known and trusted
 *  R<linear> Raise by n mm/inches before homing
 *
 * Cartesian/SCARA parameters
 *
 *  X   Home to the X endstop
 *  Y   Home to the Y endstop
 *  Z   Home to the Z endstop
 */
void GcodeSuite::G404() {

  #ifdef BCN3D_PRINT_SIMULATION
  SERIAL_ECHOLNPGM("GCode_G40_CCF function");
	safe_delay(1000); // 4 seconds delays

  for (uint8_t i = 0; i < 2; i++) {
    for (uint8_t j = 1; j < 4+i; j++) {
      safe_delay(1000); // 4 seconds delays
      SERIAL_ECHOPAIR("G404 T", i); SERIAL_ECHOPAIR(": ITERATION ",j); SERIAL_ECHOPGM(" { ");
      SERIAL_ECHOPAIR("[Right side: ", j);  SERIAL_ECHOPGM("], ");
      SERIAL_ECHOPAIR("[Left side: ", j +1);   SERIAL_ECHOPGM("], ");
      SERIAL_ECHOPAIR("[Front side: ", j +2);  SERIAL_ECHOPGM("], ");
      SERIAL_ECHOPAIR("[Back side: ", j +3);   SERIAL_ECHOPGM("], ");
      SERIAL_ECHOPAIR("[Center X: ", j +4); SERIAL_ECHOPGM("], ");
      SERIAL_ECHOPAIR("[Center Y: ", j +5); SERIAL_ECHOLNPGM("] }");
    }
  }
  SERIAL_ECHOPGM("G404 XY_PIEZO_CALIBRATION_OK");
  SERIAL_ECHOPAIR(" OFFSET_X ", 1.45);
  SERIAL_ECHOLNPAIR(" OFFSET_Y ", -2.2);
  SERIAL_ECHOLNPAIR("T1 offset X: ", 1.45);
  SERIAL_ECHOLNPAIR("T1 offset Y: ", -2.2);

	return;
	#endif

  float xPos = parser.floatval('L');
  float yPos = parser.floatval('H');

  int8_t iterations = 16;

  if(parser.seen('I')){
    iterations = parser.floatval('I');
  }

  gcode_G404_CCF(xPos,yPos,iterations);
}

inline void GcodeSuite::gcode_G404_CCF(float lPos, float hPos, uint8_t iterations) {

  //Function parameters log
  SERIAL_ECHOLNPGM("gcode_G404_CCF function");
  /*
  //Init variables
  hotend_offset[X_AXIS][1] = xBedSize > 210 ? 469.5 : 256.6;
  hotend_offset[Y_AXIS][1] = 0;

  //SELECT TOOL 0
  current_position[X_AXIS] = lPos;
  current_position[Y_AXIS] = hPos;
  tool_change(0);
  G40_moveL = true;
  //MOVE TOOL 0 TO THE LEFT OF THE HOLE
  planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
  planner.synchronize();
  float t0x;
  //T0 RABBIT X
  if(rabbit_axis(lPos,hPos,X_AXIS,&t0x,iterations,0,&angleDec)){
    current_position[Z_AXIS] = 4;
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], feedrate_mm_s,active_extruder);
    planner.synchronize();
    current_position[X_AXIS] = -53.50;
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
    planner.synchronize();
    //SELECT TOOL 1
    set_destination_from_current();
    tool_change(1);
    G40_moveL = false;
    current_position[X_AXIS] = lPos;
    current_position[Y_AXIS] = hPos;
    current_position[Z_AXIS] = 4;
    //MOVE TOOL 1 TO THE LEFT OF THE HOLE
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
    planner.synchronize();
    float t1x;
    //T1 RABBIT X
    if(rabbit_axis(lPos,hPos,X_AXIS,&t1x,iterations,1,&angleDec)){
      endstops.enable(true);
      current_position[Z_AXIS] = 4;
      planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], feedrate_mm_s,active_extruder);
      planner.synchronize();
      //SELECT TOOL 0
      tool_change(0);
      //MOVE TOOL 0 IN FRONT OF THE HOLE
      current_position[X_AXIS] = lPos+4;
      current_position[Y_AXIS] = hPos-6.5;
      planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
      planner.synchronize();
      G40_moveL = true;
      float t0y, t1y;
      //T0 RABBIT Y
      if(rabbit_axis(lPos,hPos,Y_AXIS,&t0y,iterations,0,&angleDec)){
        current_position[Z_AXIS] = 4;
        planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], feedrate_mm_s,active_extruder);
        planner.synchronize();
        current_position[X_AXIS] = -53.50;
        planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
        planner.synchronize();
        //SELECT TOOL 1
        set_destination_from_current();
        tool_change(1);
        G40_moveL = false;
        current_position[X_AXIS] = lPos+4;
        current_position[Y_AXIS] = hPos-6.5;
        current_position[Z_AXIS] = 4;
        //MOVE TOOL 1 IN FRONT OF THE HOLE
        planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
        planner.synchronize();
        //T1 RABBIT Y
        if(rabbit_axis(lPos,hPos,Y_AXIS,&t1y,iterations,1,&angleDec)){
          endstops.enable(true);
          current_position[Z_AXIS] = 4;
          planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], feedrate_mm_s,active_extruder);
          planner.synchronize();
          //SELECT TOOL 0
          tool_change(0);

          //OFFSET CALCULATION
          float xOffset, yOffset;
          xOffset = t0x - t1x;
          yOffset = t0y - t1y;

          hotend_offset[X_AXIS][1] += xOffset + piezoXoffset;
          hotend_offset[Y_AXIS][1] += yOffset + piezoYoffset;
          SERIAL_ECHOLNPAIR("T1 offset X: ", hotend_offset[X_AXIS][1]);
          SERIAL_ECHOLNPAIR("T1 offset Y: ", hotend_offset[Y_AXIS][1]);

          if (xOffset < -5 || xOffset > 5) {
            SERIAL_ERRORLNPGM("XYCalibration: offsetTooBig");
            String reason = "G404 XYCalibrationInfo: {\"type\": \"offset_too_big\", \"tool\": \"T";
            reason += active_extruder;
            reason += "\", \"axis\":\"X\",\"x_offset\":\"";
            reason += xOffset;
            reason += "\"}";
            SERIAL_ECHOLN(reason);
            SERIAL_ECHOLNPGM("G404 XY_PIEZO_CALIBRATION_KO");
          } else if (yOffset < -5 || yOffset > 5) {
            SERIAL_ERRORLNPGM("XYCalibration: offsetTooBig");
            String reason = "G404 XYCalibrationInfo: {\"type\": \"offset_too_big\", \"tool\": \"T";
            reason += active_extruder;
            reason += "\", \"axis\":\"Y\",\"y_offset\":\"";
            reason += yOffset;
            reason += "\"}";
            SERIAL_ECHOLN(reason);
            SERIAL_ECHOLNPGM("G404 XY_PIEZO_CALIBRATION_KO");
          } else {
            SERIAL_ECHOLNPGM("XYCalibration: noError");
            SERIAL_ECHOPGM("G404 XY_PIEZO_CALIBRATION_OK");
            SERIAL_ECHOPAIR(" OFFSET_X ", hotend_offset[X_AXIS][1]);
            SERIAL_ECHOLNPAIR(" OFFSET_Y ", hotend_offset[Y_AXIS][1]);
          }
          return;
        }
      }
    }
  }
  endstops.enable(true);
  current_position[Z_AXIS] = 4;
  planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], feedrate_mm_s,active_extruder);
  planner.synchronize();
  //SELECT TOOL 0
  tool_change(0);*/

}

inline void GcodeSuite::isSquareMovements(float points[4], float dims[3], uint8_t index, uint8_t rightDispl, bool* isSquare, float squareTolerance){

  G40_moveL = true;
  boolean success = false;

  /*Bed safety movement*/ //Tool 1mm inside calib hole 
  if (bedSafetyMovement()){
    SERIAL_ECHOLNPGM("ERROR");//TODO 
  }

  SERIAL_ECHOLNPGM("Left Extruder sensing");
  if (classic_axis_movements(current_position[X_AXIS],current_position[Y_AXIS],Y_AXIS,points,&success,0)) {
    SERIAL_ECHOLNPGM("ERROR");//TODO 
  }
  dims[index] = points[1]-points[0];
  SERIAL_ECHOLNPAIR("dimY = ",dims[index]);

  float centerY = (points[1]+(points[0]-points[1])/2);//Left Y
  //Move to new hole center
  current_position[Y_AXIS] = centerY;

  current_position[X_AXIS] = current_position[X_AXIS]+rightDispl;
  planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
  planner.synchronize();

  SERIAL_ECHOLNPAIR("abs(dims[index-1]-dims[index]) ",abs(dims[index-1]-dims[index]));
  *isSquare = abs(dims[index-1]-dims[index]) < squareTolerance;
}

inline void GcodeSuite::holeFinderAndSquareDetector(float centerXPos, float centerYPos, uint8_t iterations, uint8_t tool){
  float rightDispl = 1.0;
  float xPosEdge, yPosEdge, zPosEdge;

  if(hole_detector(centerXPos,centerYPos,iterations,tool,rightDispl,&xPosEdge,&yPosEdge,&zPosEdge)){
    squareDetector(rightDispl,xPosEdge,yPosEdge,zPosEdge);
  } else {
    SERIAL_ECHOLNPGM("ERROR: HOLE NOT FOUND");//TODO
  }
}

inline bool GcodeSuite::hole_detector(float centerXPos, float centerYPos, uint8_t iterations, uint8_t tool, float rightDispl, float* xPosEdge, float* yPosEdge, float* zPosEdge) {

  int octagonSize[2]={18,10};
  int squareSize[2]={8,8};
  float securityDistance = 4.0;
  float lastZ0 = 100;
  float jumpDistance = 0.9;

  float beginLeftXCoord = centerXPos-((max(octagonSize[0],squareSize[0])/2)+securityDistance);

  current_position[X_AXIS] = beginLeftXCoord;
  current_position[Y_AXIS] = centerYPos;

  planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
  planner.synchronize();
  //move to left of hole

  bool holeFound = hole_finder(beginLeftXCoord,centerYPos,X_AXIS,iterations,&lastZ0,jumpDistance,2/*mode*/);
  //at this place, current_position has X, Y and Z coordinates of left falling

  if(holeFound){
    float steppingDistance = 0.3;

    current_position[Z_AXIS] = 4;
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
    planner.synchronize();
    //4 mm upper in Z

    current_position[X_AXIS] = current_position[X_AXIS]-jumpDistance*2;
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
    planner.synchronize();

    current_position[Z_AXIS] = lastZ0;
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
    planner.synchronize();
    //goes to previous position before jumping

    holeFound = hole_finder(beginLeftXCoord,centerYPos,X_AXIS,iterations,&lastZ0,steppingDistance,2/*mode*/);
  
    *xPosEdge = current_position[X_AXIS];
    *yPosEdge = current_position[Y_AXIS];
    *zPosEdge = current_position[Z_AXIS];

    if(holeFound){
      current_position[X_AXIS] = current_position[X_AXIS]+rightDispl;
      planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
      planner.synchronize();
      //move steppingDistance right away from hole edge
    } else {
      SERIAL_ECHOLNPGM("ERROR");//TODO
      return false;
    }
  } else {
    SERIAL_ECHOLNPGM("ERROR");//TODO
    return false;
  }
  return true;
}