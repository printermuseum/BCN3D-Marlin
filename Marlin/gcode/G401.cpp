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

class DiffsCalculator{
  private:
    float centersDiff[2][2];
  public:
    inline bool calc(float oldCenter[2][2], float newCenter[2][2], float dXT0, float dYT0, float dXT1, float dYT1){

      centersDiff[0][0] = abs(oldCenter[0][0] - newCenter[0][0]);
      centersDiff[0][1] = abs(oldCenter[0][1] - newCenter[0][1]);
      centersDiff[1][0] = abs(oldCenter[1][0] - newCenter[1][0]);
      centersDiff[1][1] = abs(oldCenter[1][1] - newCenter[1][1]);

      bool toReturn = true;

      if(dXT0 >= 0){
          toReturn = toReturn && centersDiff[0][0]<=dXT0;
          SERIAL_ECHOLNPAIR("dXT0 ",dXT0);
          SERIAL_ECHOLNPAIR("centersDiff[0][0] ",centersDiff[0][0]);
      }

      if(dYT0 >= 0){
          toReturn = toReturn && centersDiff[0][1]<=dYT0;
          SERIAL_ECHOLNPAIR("dYT0 ",dYT0);
          SERIAL_ECHOLNPAIR("centersDiff[0][1] ",centersDiff[0][1]);
      }

      if(dXT1 >= 0){
          toReturn = toReturn && centersDiff[1][0]<=dXT1;
          SERIAL_ECHOLNPAIR("dXT1 ",dXT1);
          SERIAL_ECHOLNPAIR("centersDiff[1][0] ",centersDiff[1][0]);
      }

      if(dYT1 >= 0){
          toReturn = toReturn && centersDiff[1][1]<=dYT1;
          SERIAL_ECHOLNPAIR("dYT1 ",dYT1);
          SERIAL_ECHOLNPAIR("centersDiff[1][1] ",centersDiff[1][1]);
      }

        return toReturn;
    }

    inline void setOldCenter(float oldCenter[2][2], float center[2][2]){
      oldCenter[0][0] = center[0][0];
      oldCenter[0][1] = center[0][1];
      oldCenter[1][0] = center[1][0];
      oldCenter[1][1] = center[1][1];

      SERIAL_ECHOLNPGM("setOldCenter");
    }
};

class DiffsDummy : public DiffsCalculator{
  public:
    inline bool calc(float oldCenter[2][2], float newCenter[2][2], float dXT0, float dYT0, float dXT1, float dYT1){
      SERIAL_ECHOLNPGM("calc DUMMY");
      return false;
    }

    inline void setOldCenter(float oldCenter[2][2], float center[2][2]){
      SERIAL_ECHOLNPGM("setOldCenter DUMMY");
    }
};

/**
 * G401: 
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
void GcodeSuite::G401() {

  #ifdef BCN3D_PRINT_SIMULATION
  SERIAL_ECHOLNPGM("GCode_G40_CCF function");
	safe_delay(1000); // 4 seconds delays

  for (uint8_t i = 0; i < 2; i++) {
    for (uint8_t j = 1; j < 4+i; j++) {
      safe_delay(1000); // 4 seconds delays
      SERIAL_ECHOPAIR("G401 T", i); SERIAL_ECHOPAIR(": ITERATION ",j); SERIAL_ECHOPGM(" { ");
      SERIAL_ECHOPAIR("[Right side: ", j);  SERIAL_ECHOPGM("], ");
      SERIAL_ECHOPAIR("[Left side: ", j +1);   SERIAL_ECHOPGM("], ");
      SERIAL_ECHOPAIR("[Front side: ", j +2);  SERIAL_ECHOPGM("], ");
      SERIAL_ECHOPAIR("[Back side: ", j +3);   SERIAL_ECHOPGM("], ");
      SERIAL_ECHOPAIR("[Center X: ", j +4); SERIAL_ECHOPGM("], ");
      SERIAL_ECHOPAIR("[Center Y: ", j +5); SERIAL_ECHOLNPGM("] }");
    }
  }
  SERIAL_ECHOPGM("G401 XY_PIEZO_CALIBRATION_OK");
  SERIAL_ECHOPAIR(" OFFSET_X ", 1.45);
  SERIAL_ECHOLNPAIR(" OFFSET_Y ", -2.2);
  SERIAL_ECHOLNPAIR("T1 offset X: ", 1.45);
  SERIAL_ECHOLNPAIR("T1 offset Y: ", -2.2);

	return;
	#endif

  float xPos = parser.floatval('X');
  float yPos = parser.floatval('Y');
  float speed = 5;//old feedrate_mm_s = 5;
  int iter = 15;
  float dXT0=0.025, dYT0=0.025, dXT1=0.025, dYT1=0.025;
  
  if(parser.seen('F')){
    speed = parser.floatval('F');
  }

  if(parser.seen('A')){
    dXT0 = abs(parser.floatval('A'));
  }

  if(parser.seen('B')){
    dYT0 = abs(parser.floatval('B'));
  }

  if(parser.seen('C')){
    dXT1 = abs(parser.floatval('C'));
  }

  if(parser.seen('D')){
    dYT1 = abs(parser.floatval('D'));
  }

  if(parser.seen('I')){
    iter = parser.floatval('I');
  }

  gcode_G40_CCF(xPos,yPos,speed,iter,dXT0,dYT0,dXT1,dYT1);
}

inline void GcodeSuite::gcode_G40_CCF(float xPos, float yPos, float speed, int iter, float dXT0, float dYT0, float dXT1, float dYT1) {

  //Function parameters log
  SERIAL_ECHOLNPGM("GCode_G40_CCF function");
  SERIAL_ECHOLNPAIR("xPos ", xPos);
  SERIAL_ECHOLNPAIR("yPos ", yPos);
  SERIAL_ECHOLNPAIR("speed ", speed);
  SERIAL_ECHOLNPAIR("iter ", iter);
  SERIAL_ECHOLNPAIR("dXT0 ", dXT0);
  SERIAL_ECHOLNPAIR("dYT0 ", dYT0);
  SERIAL_ECHOLNPAIR("dXT1 ", dXT1);
  SERIAL_ECHOLNPAIR("dYT1 ", dYT1);

  //Init variables
  hotend_offset[X_AXIS][1] = xBedSize > 210 ? 469.5 : 256.6;
  hotend_offset[Y_AXIS][1] = 0;
  feedrate_mm_s = speed;
  
  bool success = true;
  float points[8] = {0};
  float oldCenter[2][2];
  float center[2][2];
  center[0][0] = 0.0;//Left X
  center[0][1] = 0.0;//Left Y
  center[1][0] = 0.0;//Right X
  center[1][1] = 0.0;//Right Y

  DiffsCalculator *diffsCalc = new DiffsCalculator();
  DiffsDummy *evalDiffs = new DiffsDummy();

  for (int8_t i=0; i<2; i++) {
    bool exit = false;
    //Tool Find center
    feedrate_mm_s = speed;
    AxisEnum currentAxis = X_AXIS;

    /*planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
    planner.synchronize();*/
    
    //Select tool and make them independent (G40_moveL is an interruption flag)
    if (i == 0) {
      current_position[X_AXIS] = xPos;
      current_position[Y_AXIS] = yPos;
      tool_change(0);
      G40_moveL = true;
      SERIAL_ECHOLNPGM("Left Extruder sensing");
    } else {
      tool_change(1);
      G40_moveL = false;
      current_position[X_AXIS] = xPos;
      current_position[Y_AXIS] = yPos;
      SERIAL_ECHOLNPGM("Right Extruder sensing");
    }

    //Move Tool to hole coords
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
    planner.synchronize();

    /*Bed safety movement*/ //Tool 1mm inside calib hole 
    if (bedSafetyMovement()){
      SERIAL_ECHOLNPGM("G401 XY_PIEZO_CALIBRATION_KO");
      delete(diffsCalc);
      delete(evalDiffs);
      return NULL;
    }

    //Sense the 4 points in the hole
    if (piezo_testing_movements_optimized(xPos,yPos,xPos,yPos,currentAxis,points,&success,!G40_moveL)) {
      SERIAL_ECHOLNPGM("G401 XY_PIEZO_CALIBRATION_KO");
      delete(diffsCalc);
      delete(evalDiffs);
      return NULL;
    }

    if (success) {
      if (G40_moveL) {  //T0 selected
        center[0][0] = (points[0]-(points[0]-points[1])/2);//Left X
        center[0][1] = (points[3]+(points[2]-points[3])/2);//Left Y

        SERIAL_ECHOPGM("G401 T0: ITERATION 1 { ");
        SERIAL_ECHOPAIR("[Right side: ", points[0]);  SERIAL_ECHOPGM("], ");
        SERIAL_ECHOPAIR("[Left side: ", points[1]);   SERIAL_ECHOPGM("], ");
        SERIAL_ECHOPAIR("[Front side: ", points[2]);  SERIAL_ECHOPGM("], ");
        SERIAL_ECHOPAIR("[Back side: ", points[3]);   SERIAL_ECHOPGM("], ");
        SERIAL_ECHOPAIR("[Center X: ", center[0][0]); SERIAL_ECHOPGM("], ");
        SERIAL_ECHOPAIR("[Center Y: ", center[0][1]); SERIAL_ECHOLNPGM("] }");
      } else {  //T1 selected
        center[1][0] = (points[4]-(points[4]-points[5])/2);//Right X
        center[1][1] = (points[7]+(points[6]-points[7])/2);//Right Y

        SERIAL_ECHOPGM("G401 T1: ITERATION 1 { ");
        SERIAL_ECHOPAIR("[Rigth side: ", points[4]);  SERIAL_ECHOPGM("], ");
        SERIAL_ECHOPAIR("[Left side: ", points[5]);   SERIAL_ECHOPGM("], ");
        SERIAL_ECHOPAIR("[Front side: ", points[6]);  SERIAL_ECHOPGM("], ");
        SERIAL_ECHOPAIR("[Back side: ", points[7]);   SERIAL_ECHOPGM("], ");
        SERIAL_ECHOPAIR("[Center X: ", center[1][0]); SERIAL_ECHOPGM("], ");
        SERIAL_ECHOPAIR("[Center Y: ", center[1][1]); SERIAL_ECHOLNPGM("] }");
      }

      if(!(dXT0>0 || dYT0>0 || dXT1>0 || dYT1>0)){//NO DIFFS PARAMETERS SET
        diffsCalc = evalDiffs;
      }

      for(int j=0;j<iter && success && !exit;j++){
        
        diffsCalc->setOldCenter(oldCenter,center);

        //Move to new hole center
        if (G40_moveL) {
          current_position[X_AXIS] = center[0][0];
          current_position[Y_AXIS] = center[0][1];
        } else {
          current_position[X_AXIS] = center[1][0];
          current_position[Y_AXIS] = center[1][1];
        }

        planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(1000),active_extruder);
        planner.synchronize();
        
        if (piezo_testing_movements_optimized(center[0][0],center[0][1],center[1][0],center[1][1],currentAxis,points,&success,!G40_moveL)) {
          delete(diffsCalc);
          delete(evalDiffs);
          return NULL;
        }

        if (G40_moveL) {  //T0 selected
          center[0][0] = (points[0]-(points[0]-points[1])/2);//Left X
          center[0][1] = (points[3]+(points[2]-points[3])/2);//Left Y

          SERIAL_ECHOPAIR("G401 T0: ITERATION ",j+2);   SERIAL_ECHOPGM(" { ");
          SERIAL_ECHOPAIR("[Right side: ", points[0]);  SERIAL_ECHOPGM("], ");
          SERIAL_ECHOPAIR("[Left side: ", points[1]);   SERIAL_ECHOPGM("], ");
          SERIAL_ECHOPAIR("[Front side: ", points[2]);  SERIAL_ECHOPGM("], ");
          SERIAL_ECHOPAIR("[Back side: ", points[3]);   SERIAL_ECHOPGM("], ");
          SERIAL_ECHOPAIR("[Center X: ", center[0][0]); SERIAL_ECHOPGM("], ");
          SERIAL_ECHOPAIR("[Center Y: ", center[0][1]); SERIAL_ECHOLNPGM("] }");
        } else {  //T1 selected
          center[1][0] = (points[4]-(points[4]-points[5])/2);//Right X
          center[1][1] = (points[7]+(points[6]-points[7])/2);//Right Y

          SERIAL_ECHOPAIR("G401 T1: ITERATION ",j+2);   SERIAL_ECHOPGM(" { ");
          SERIAL_ECHOPAIR("Rigth side: ", points[4]);  SERIAL_ECHOPGM("], ");
          SERIAL_ECHOPAIR("Left side: ", points[5]);   SERIAL_ECHOPGM("], ");
          SERIAL_ECHOPAIR("Front side: ", points[6]);  SERIAL_ECHOPGM("], ");
          SERIAL_ECHOPAIR("Back side: ", points[7]);   SERIAL_ECHOPGM("], ");
          SERIAL_ECHOPAIR("Center X: ", center[1][0]); SERIAL_ECHOPGM("], ");
          SERIAL_ECHOPAIR("Center Y: ", center[1][1]); SERIAL_ECHOLNPGM("] }");
        }
        exit = diffsCalc->calc(oldCenter,center,dXT0,dYT0,dXT1,dYT1);
      }
    }
    //Give some space between extruder and bed
    G40_raisingBedSafely = false;

    current_position[Z_AXIS] = 5 + 5*i;
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
    planner.synchronize();

    if (!exit) {
      SERIAL_ECHOLNPGM("XYCalibration: centerNotFound");
      String reason = "G401 XYCalibrationInfo: {\"type\": \"center_not_found\", \"tool\": \"T";
      reason += active_extruder;
      reason += "\", \"more_info\":\"Iterations limit reached.\"}";
      SERIAL_ECHOLN(reason);
      SERIAL_ECHOLNPGM("G401 XY_PIEZO_CALIBRATION_KO");
      delete(diffsCalc);
      delete(evalDiffs);
      return NULL;
    } 
  }

  //Calculate & save offset and final logs
  float midCenter[2];
  midCenter[0] = center[0][0] - center[1][0];
  midCenter[1] = center[0][1] - center[1][1];

  SERIAL_ECHOLNPAIR("MidCenter X: ", midCenter[0]);
  SERIAL_ECHOLNPAIR("MidCenter Y: ", midCenter[1]);

  float xOffset, yOffset;
  xOffset = midCenter[0];
  yOffset = midCenter[1];

  hotend_offset[X_AXIS][1] += xOffset + piezoXoffset;
  hotend_offset[Y_AXIS][1] += yOffset + piezoYoffset;
  SERIAL_ECHOLNPAIR("T1 offset X: ", hotend_offset[X_AXIS][1]);
  SERIAL_ECHOLNPAIR("T1 offset Y: ", hotend_offset[Y_AXIS][1]);

  //Memory disallocation
  delete(diffsCalc);
  delete(evalDiffs);

  //Home X 
  endstops.enable(true);
  current_position[X_AXIS] = hotend_offset[X_AXIS][1]-(xOffset + piezoXoffset);
  planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
  planner.synchronize();

  if (xOffset < -5 || xOffset > 5) {
    SERIAL_ERRORLNPGM("XYCalibration: offsetTooBig");
    String reason = "G401 XYCalibrationInfo: {\"type\": \"offset_too_big\", \"tool\": \"T";
    reason += active_extruder;
    reason += "\", \"axis\":\"X\",\"x_offset\":\"";
    reason += xOffset;
    reason += "\"}";
    SERIAL_ECHOLN(reason);
    SERIAL_ECHOLNPGM("G401 XY_PIEZO_CALIBRATION_KO");
  } else if (yOffset < -5 || yOffset > 5) {
    SERIAL_ERRORLNPGM("XYCalibration: offsetTooBig");
    String reason = "G401 XYCalibrationInfo: {\"type\": \"offset_too_big\", \"tool\": \"T";
    reason += active_extruder;
    reason += "\", \"axis\":\"Y\",\"y_offset\":\"";
    reason += yOffset;
    reason += "\"}";
    SERIAL_ECHOLN(reason);
    SERIAL_ECHOLNPGM("G401 XY_PIEZO_CALIBRATION_KO");
  } else {
    SERIAL_ECHOLNPGM("XYCalibration: noError");
    SERIAL_ECHOPGM("G401 XY_PIEZO_CALIBRATION_OK");
    SERIAL_ECHOPAIR(" OFFSET_X ", hotend_offset[X_AXIS][1]);
    SERIAL_ECHOLNPAIR(" OFFSET_Y ", hotend_offset[Y_AXIS][1]);
  }
}

inline bool GcodeSuite::piezo_testing_movements_optimized(float xPosLeft, float yPosLeft, float xPosRight, float yPosRight, AxisEnum currentAxis, float* points, bool* success, bool rightTool) {

  float xPos = xPosLeft, yPos = yPosLeft;

  if (rightTool) {
    xPos = xPosRight;
    yPos = yPosRight;
  }

  for (uint8_t i = 0; i < 4; i++) {
    //Go to hole center
    current_position[X_AXIS] = xPos;
    current_position[Y_AXIS] = yPos;
    current_position[Z_AXIS] = -1;
    
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], feedrate_mm_s,active_extruder);
    planner.synchronize();

    destination[X_AXIS] = xPos;
    destination[Y_AXIS] = yPos;

    //Load in 'destination' the direction of the next movement
    if (i % 2 == 0) {
      if (i != 0) currentAxis = currentAxis == X_AXIS ? Y_AXIS : X_AXIS;
      destination[currentAxis] += 7.5;          
    } else {
      destination[currentAxis] -= 7.5;  
    }

    String direction = "right";

    if(currentAxis == X_AXIS){
      if(destination[X_AXIS] < 0){
        direction = "left";
      }
    } else {
      if(destination[Y_AXIS] < 0){
        direction = "front";
      } else {
        direction = "back";
      }
    }

    setup_for_endstop_or_probe_move();

    // If G40 fails throw an error
    if (G40_run_probe(xPos, yPos)) {
      points[i+rightTool*4] = current_position[currentAxis];
    } else {
      *success = false;
      endstops.enable(false);
      current_position[Z_AXIS] = 38;
      planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
      planner.synchronize();
      SERIAL_ERROR_START();
      SERIAL_ERRORLNPGM("XYCalibration: missedSignal");
      String extr = "T0";
      if(rightTool){
        extr = "T1";
      }
      String axis = "X";
      if(currentAxis != X_AXIS){
        axis = "Y";
      }

      String reason = "G401 XYCalibrationInfo: {\"type\": \"missed_signal\", \"tool\": ";
      reason += extr;
      reason += "\", \"axis\":\"" + axis;
      reason += "\",\"direction\":\"" + direction;
      reason += "\"}";
      SERIAL_ECHOLN(reason);
      return true; //Failed
    }
    clean_up_after_endstop_or_probe_move();
  }
  G40_raisingBedSafely = false;
  return false; //Success
}

inline bool GcodeSuite::bedSafetyMovement() {
  safe_delay(2000);
  endstops.enable(true);
  G40_raisingBedSafely = true;

  current_position[Z_AXIS] = -1;
  planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
  planner.synchronize();
  destination[Z_AXIS] = -1;

  if (G40_raisingBedFailed == true) {
    endstops.enable(false);
    current_position[Z_AXIS] = 38;
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
    planner.synchronize();
    G40_raisingBedSafely = false;
    G40_raisingBedFailed = false;
    String extr = "T0";
    if(active_extruder > 0){
      extr = "T1";
    }
    String reason = "G401 XYCalibrationInfo: {\"type\": \"bed_collapsed\", \"tool\": \"";
    reason += extr;
    reason += "\", \"axis\":\"Z\",\"direction\":\"down\",\"position\":{\"X\":\"";
    reason += current_position[X_AXIS];
    reason += "\",\"Y\":\"";
    reason += current_position[Y_AXIS];
    reason += "\"}}";
    SERIAL_ECHOLN(reason);
    SERIAL_ERRORLNPGM("XYCalibration: bedCollapsed");
    return true;
  }

  endstops.enable(false);
  G40_raisingBedSafely = false;
  return false;
}