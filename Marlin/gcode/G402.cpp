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

class DiffsCalculatorY{
  public:
    inline bool calc(float oldCenterVal, float newCenterVal, float diff){

      float centersDiff;

      centersDiff = abs(oldCenterVal - newCenterVal);

      bool toReturn = true;

      if(diff >= 0){
        toReturn = toReturn && centersDiff<=diff;
      }
      
      return toReturn;
    }

    inline void setOldCenter(float oldCenter[2][2], float center[2][2]){
      oldCenter[0][0] = center[0][0];
      oldCenter[0][1] = center[0][1];
      oldCenter[1][0] = center[1][0];
      oldCenter[1][1] = center[1][1];
    }
};

bool GcodeSuite::errorDescribed = false;

/**
 * G402: 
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
void GcodeSuite::G402() {

  #ifdef BCN3D_PRINT_SIMULATION
	safe_delay(1000); // 4 seconds delays

  for (uint8_t i = 0; i < 2; i++) {
    for (uint8_t j = 1; j < 4+i; j++) {
      safe_delay(1000); // 4 seconds delays
      SERIAL_ECHOPAIR("G402 T", i); SERIAL_ECHOPAIR(": ITERATION ",j); SERIAL_ECHOPGM(" { ");
      SERIAL_ECHOPAIR("[Right side: ", j);  SERIAL_ECHOPGM("], ");
      SERIAL_ECHOPAIR("[Left side: ", j +1);   SERIAL_ECHOPGM("], ");
      SERIAL_ECHOPAIR("[Front side: ", j +2);  SERIAL_ECHOPGM("], ");
      SERIAL_ECHOPAIR("[Back side: ", j +3);   SERIAL_ECHOPGM("], ");
      SERIAL_ECHOPAIR("[Center X: ", j +4); SERIAL_ECHOPGM("], ");
      SERIAL_ECHOPAIR("[Center Y: ", j +5); SERIAL_ECHOLNPGM("] }");
    }
  }
  SERIAL_ECHOPGM("G402 XY_PIEZO_CALIBRATION_OK");
  SERIAL_ECHOPAIR(" OFFSET_X ", 1.45);
  SERIAL_ECHOLNPAIR(" OFFSET_Y ", -2.2);
  SERIAL_ECHOLNPAIR("T1 offset X: ", 1.45);
  SERIAL_ECHOLNPAIR("T1 offset Y: ", -2.2);

	return;
	#endif

  float xPos = parser.floatval('X');
  float yPos = parser.floatval('Y');
  int8_t iterations = 16;

  if(parser.seen('I')){
    iterations = parser.floatval('I');
  }

  int8_t mode = -1;

  if(parser.seen('M')){
    mode = parser.intval('M');
  }
  
  if(mode > 3 || mode < 2){
    SERIAL_ECHOLNPGM("G402 XYCalibration: noModeProvided");
    SERIAL_ECHOLNPGM("G402 XYCalibrationInfo: {\"type\": \"no_mode_provided\", \"more_info\":\"M parameter is needed\"}");
    SERIAL_ECHOLNPGM("G402 XY_PIEZO_CALIBRATION_KO");
    return;
  }

/*
  "M" PARAMETER ---> MODE

  2. Classic Piezo (original)
  3. Turned Piezo (new) 
   _____________________________________________________________________
  |  MODE  |  X calibration | Y calibration  | X calibration info calcs |
  |--------|----------------|----------------|--------------------------|
  |   2    |    rabbit      |   classic      |             -            |
  |--------|----------------|----------------|--------------------------|
  |   3    |    classic     |   classic      |          rabbit          |
  |--------|----------------|----------------|--------------------------| 
*/

  errorDescribed = false;
  if(!gcode_G402_CCF(xPos,yPos,iterations,mode)){
    SERIAL_ECHOLNPGM("G402 XY_PIEZO_CALIBRATION_KO");
  }
}

inline bool GcodeSuite::gcode_G402_CCF(float xPos, float yPos, uint8_t iterations, uint8_t mode) {
  //Function parameters log
  SERIAL_ECHOLNPGM("gcode_G40_CCF function");

  float rightDispl = 1;

  //Init variables
  hotend_offset[X_AXIS][1] = xBedSize > 210 ? 469.5 : 256.6;
  hotend_offset[Y_AXIS][1] = 0;

  //SELECT TOOL 0
  tool_change(0);
  G40_moveL = true;
  float t0x;

  bool exit = false;
  bool exitClassicX = mode==2;
  bool success = true;

  float oldCenter[2][2];
  oldCenter[0][0] = 0.0;
  oldCenter[0][1] = 0.0;
  oldCenter[1][0] = 0.0;
  oldCenter[1][1] = 0.0;
  float center[2][2];
  center[0][0] = 0.0;
  center[0][1] = 0.0;
  center[1][0] = 0.0;
  center[1][1] = 0.0;
  float points[2][2][2];//points[TOOL][Axis][possitive|negative]
  points[0][0][0] = 0.0;
  points[0][0][1] = 0.0;
  points[0][1][0] = 0.0;
  points[0][1][1] = 0.0;
  points[1][0][0] = 0.0;
  points[1][0][1] = 0.0;
  points[1][1][0] = 0.0;
  points[1][1][1] = 0.0;

  float dXT0=0.025, dXT1=0.025, dYT0=0.025, dYT1=0.025;
  float anglesDec[3]= {0.0,0.0,0.0};
  float xHolePositionT0 = 0.0;
  float yHolePositionT0 = yPos;

  DiffsCalculatorY *diffsCalc = new DiffsCalculatorY();

  //T0 RABBIT X
  if(rabbit_axis(xPos,yPos,X_AXIS,&t0x,iterations,0,anglesDec,&xHolePositionT0,&yHolePositionT0,mode)){
    
    current_position[X_AXIS] = current_position[X_AXIS]+rightDispl;
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
    planner.synchronize();
    //move steppingDistance right away from hole edge
    
    //tool_change(0);
    G40_moveL = true;
    SERIAL_ECHOLNPGM("Left Extruder sensing");

    /*Bed safety movement*/ //Tool 1mm inside calib hole 
    destination[Z_AXIS] = -1;

    //Sense the 4 points in the hole
    if (!classic_axis_movements(current_position[X_AXIS],current_position[Y_AXIS],Y_AXIS,points[0][1],&success,0)) {
      delete(diffsCalc);
      diffsCalc=NULL;
      return false;
    }
    
    center[0][1] = (points[0][1][1]+(points[0][1][0]-points[0][1][1])/2);
    current_position[Y_AXIS] = center[0][1];
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(1000),active_extruder);
    planner.synchronize();

    if(mode != 2){
      if (!classic_axis_movements(current_position[X_AXIS],current_position[Y_AXIS],X_AXIS,points[0][0],&success,0)) {
        delete(diffsCalc);
        diffsCalc=NULL;
        return false;
      }

      center[0][0] = (points[0][0][1]+(points[0][0][0]-points[0][0][1])/2);
      current_position[X_AXIS] = center[0][0];
      planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(1000),active_extruder);
      planner.synchronize();
    }

    SERIAL_ECHOPGM("G402 T0: ITERATION 1 { ");
    if(!exitClassicX){
      SERIAL_ECHOPAIR("[Left side: ", points[0][0][0]);  SERIAL_ECHOPGM("], ");
      SERIAL_ECHOPAIR("[Right side: ", points[0][0][1]);
      SERIAL_ECHOPGM("], "); SERIAL_ECHOPAIR("[Center X: ", center[0][0]);
    }
    if(!exit){
        if(!exitClassicX){
          SERIAL_ECHOPGM("], ");
        }
        SERIAL_ECHOPAIR("[Front side: ", points[0][1][0]);  SERIAL_ECHOPGM("], ");
        SERIAL_ECHOPAIR("[Back side: ", points[0][1][1]);
        SERIAL_ECHOPGM("], "); SERIAL_ECHOPAIR("[Center Y: ", center[0][1]);
    }

    SERIAL_ECHOLNPGM("] }");
    
    //if (success) {
      SERIAL_ECHOLNPAIR("center[0][0] ",center[0][0]);
      SERIAL_ECHOLNPAIR("center[0][1] ",center[0][1]);

      for(int j=0;j<iterations && success && (!exit || !exitClassicX);j++){
        diffsCalc->setOldCenter(oldCenter,center);

        //float centerVal = 0;
        if(mode != 2){
          current_position[X_AXIS] = center[0][0];
        }
        current_position[Y_AXIS] = center[0][1];
        //centerVal = center[0][1];

        planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(1000),active_extruder);
        planner.synchronize();
        
        if (!exit && !classic_axis_movements(current_position[X_AXIS],current_position[Y_AXIS],Y_AXIS,points[0][1],&success,0)) {
          delete(diffsCalc);
          diffsCalc=NULL;
          return false;
        }

        center[0][1] = (points[0][1][1]+(points[0][1][0]-points[0][1][1])/2);
        current_position[Y_AXIS] = center[0][1];
        planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(1000),active_extruder);
        planner.synchronize();

        if(mode != 2){
          if (!exitClassicX && !classic_axis_movements(current_position[X_AXIS],current_position[Y_AXIS],X_AXIS,points[0][0],&success,0)) {
            delete(diffsCalc);
            diffsCalc=NULL;
            return false;
          }

          center[0][0] = (points[0][0][1]+(points[0][0][0]-points[0][0][1])/2);
          current_position[X_AXIS] = center[0][0];
          planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(1000),active_extruder);
          planner.synchronize();
        }

        SERIAL_ECHOPAIR("G402 T0: ITERATION ",j+2);   SERIAL_ECHOPGM(" { ");
        if(!exitClassicX){
          SERIAL_ECHOPAIR("[Left side: ", points[0][0][0]);  SERIAL_ECHOPGM("], ");
          SERIAL_ECHOPAIR("[Right side: ", points[0][0][1]);
          SERIAL_ECHOPGM("], "); SERIAL_ECHOPAIR("[Center X: ", center[0][0]);
        }
        if(!exit){
            if(!exitClassicX){
              SERIAL_ECHOPGM("], ");
            }
            SERIAL_ECHOPAIR("[Front side: ", points[0][1][0]);  SERIAL_ECHOPGM("], ");
            SERIAL_ECHOPAIR("[Back side: ", points[0][1][1]);
            SERIAL_ECHOPGM("], "); SERIAL_ECHOPAIR("[Center Y: ", center[0][1]);
        }

        SERIAL_ECHOLNPGM("] }");

        if(!exit){
          exit = diffsCalc->calc(oldCenter[0][1],center[0][1],dYT0);
        }
        
        if(!exitClassicX){
          exitClassicX = diffsCalc->calc(oldCenter[0][0],center[0][0],dXT0);
        }
      }
    //}

    //Give some space between extruder and bed
    G40_raisingBedSafely = false;

    current_position[Z_AXIS] = 10;
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
    planner.synchronize();

    if (!exit) {
      if(!errorDescribed){
        SERIAL_ECHOPGM("G402 XYCalibrationInfo: {\"type\": \"center_not_found\", \"tool\": \"");
        SERIAL_ECHOPAIR("T",active_extruder);
        SERIAL_ECHOLNPGM("\", \"more_info\":\"Iterations limit reached.\"}");
        SERIAL_ECHOLNPGM("XYCalibration: centerNotFound");
        errorDescribed=true;
      }
      delete(diffsCalc);
      diffsCalc=NULL;
      return false;
    }
  
    current_position[X_AXIS] = -53.50;
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
    planner.synchronize();
    //SELECT TOOL 1
    set_destination_from_current();
    tool_change(1);
    G40_moveL = false;

    float t1x;
    anglesDec[0] = 0.0;
    anglesDec[1] = 0.0;
    anglesDec[2] = 0.0;
    //T1 RABBIT X
    if(rabbit_axis(xHolePositionT0-5,yHolePositionT0,X_AXIS,&t1x,iterations,1,anglesDec,&xHolePositionT0,&yHolePositionT0,mode)){
      G40_moveL = false;
      SERIAL_ECHOLNPGM("Right Extruder sensing");

      //Move Tool to hole coords
      current_position[X_AXIS] = current_position[X_AXIS]+rightDispl;
      planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
      planner.synchronize();

      /*Bed safety movement*/ //Tool 1mm inside calib hole 
      destination[Z_AXIS] = -1;
      exit = false;
      exitClassicX = mode==2;

      //Sense the 4 points in the hole
      if (!classic_axis_movements(current_position[X_AXIS],current_position[Y_AXIS],Y_AXIS,points[1][1],&success,0)) {
        delete(diffsCalc);
        diffsCalc=NULL;
        return false;
      }
      
      center[1][1] = (points[1][1][1]+(points[1][1][0]-points[1][1][1])/2);
      current_position[Y_AXIS] = center[1][1];
      planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(1000),active_extruder);
      planner.synchronize();

      if(mode != 2){
        if (!classic_axis_movements(current_position[X_AXIS],current_position[Y_AXIS],X_AXIS,points[1][0],&success,0)) {
          delete(diffsCalc);
          diffsCalc=NULL;
          return false;
        }

        center[1][0] = (points[1][0][1]+(points[1][0][0]-points[1][0][1])/2);
        current_position[X_AXIS] = center[1][0];
        planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(1000),active_extruder);
        planner.synchronize();
      }

      //if (success) {
        center[1][1] = (points[1][1][1]+(points[1][1][0]-points[1][1][1])/2);//Right Y
        SERIAL_ECHOPGM("G402 T1: ITERATION 1 { ");
        if(!exitClassicX){
          SERIAL_ECHOPAIR("[Left side: ", points[1][0][0]);  SERIAL_ECHOPGM("], ");
          SERIAL_ECHOPAIR("[Right side: ", points[1][0][1]);
          SERIAL_ECHOPGM("], "); SERIAL_ECHOPAIR("[Center X: ", center[1][0]);
        }
        if(!exit){
            if(!exitClassicX){
              SERIAL_ECHOPGM("], ");
            }
            SERIAL_ECHOPAIR("[Front side: ", points[1][1][0]);  SERIAL_ECHOPGM("], ");
            SERIAL_ECHOPAIR("[Back side: ", points[1][1][1]);
            SERIAL_ECHOPGM("], "); SERIAL_ECHOPAIR("[Center Y: ", center[1][1]);
        }
        
        SERIAL_ECHOLNPGM("] }");

        for(int j=0;j<iterations && success && (!exit || !exitClassicX);j++){
          
          diffsCalc->setOldCenter(oldCenter,center);

          //float centerVal = 0;
          //Move to new hole center
          if(mode != 2){
            current_position[X_AXIS] = center[1][0];
          }
          current_position[Y_AXIS] = center[1][1];
          //centerVal = center[1][1];
          
          planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(1000),active_extruder);
          planner.synchronize();
          
          if (!exit && !classic_axis_movements(current_position[X_AXIS],current_position[Y_AXIS],Y_AXIS,points[1][1],&success,0)) {
            delete(diffsCalc);
            diffsCalc=NULL;
            return false;
          }

          center[1][1] = (points[1][1][1]+(points[1][1][0]-points[1][1][1])/2);
          current_position[Y_AXIS] = center[1][1];
          planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(1000),active_extruder);
          planner.synchronize();

          if(mode != 2){
            if (!exitClassicX && !classic_axis_movements(current_position[X_AXIS],current_position[Y_AXIS],X_AXIS,points[1][0],&success,0)) {
              delete(diffsCalc);
              diffsCalc=NULL;
              return false;
            }

            center[1][0] = (points[1][0][1]+(points[1][0][0]-points[1][0][1])/2);
            current_position[X_AXIS] = center[1][0];
            planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(1000),active_extruder);
            planner.synchronize();
          }
          
          SERIAL_ECHOPAIR("G402 T1: ITERATION ",j+2);   SERIAL_ECHOPGM(" { ");

          if(!exitClassicX){
            SERIAL_ECHOPAIR("[Left side: ", points[1][0][0]);  SERIAL_ECHOPGM("], ");
            SERIAL_ECHOPAIR("[Right side: ", points[1][0][1]);
            SERIAL_ECHOPGM("], "); SERIAL_ECHOPAIR("[Center X: ", center[1][0]);
          }
          if(!exit){
              if(!exitClassicX){
                SERIAL_ECHOPGM("], ");
              }
              SERIAL_ECHOPAIR("[Front side: ", points[1][1][0]);  SERIAL_ECHOPGM("], ");
              SERIAL_ECHOPAIR("[Back side: ", points[1][1][1]);
              SERIAL_ECHOPGM("], "); SERIAL_ECHOPAIR("[Center Y: ", center[1][1]);
          }

          SERIAL_ECHOLNPGM("] }");

          if(!exit){
            exit = diffsCalc->calc(oldCenter[1][1],center[1][1],dYT1);
          }
          
          if(!exitClassicX){
            exitClassicX = diffsCalc->calc(oldCenter[1][0],center[1][0],dXT1);
          }
        }
      //}


      //Give some space between extruder and bed
      G40_raisingBedSafely = false;

      current_position[Z_AXIS] = 4;
      planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
      planner.synchronize();

      if (!exit) {
        if(!errorDescribed){
          SERIAL_ECHOPGM("G402 XYCalibrationInfo: {\"type\": \"center_not_found\", \"tool\": \"");
          SERIAL_ECHOPAIR("T",active_extruder);
          SERIAL_ECHOLNPGM("\", \"more_info\":\"Iterations limit reached.\"}");
          SERIAL_ECHOLNPGM("XYCalibration: centerNotFound");
          errorDescribed=true;
        }
        delete(diffsCalc);
        diffsCalc=NULL;
        return false;
      }

      //OFFSET CALCULATION
      float rabbitXOffset, xOffset, yOffset;

      yOffset = center[0][1] - center[1][1];

      rabbitXOffset = t0x - t1x;

      //switch(mode){
      if(mode != 3){//mode==2
        xOffset = rabbitXOffset;
      } else {//mode==3
        rabbitXOffset += hotend_offset[X_AXIS][1] + piezoXoffset;
        SERIAL_ECHOLNPAIR("T1 rabbit offset X: ",rabbitXOffset);
        SERIAL_ECHOLNPAIR("T1 rabbit offset Y: ",hotend_offset[Y_AXIS][1]);

        float classicXOffset;
        classicXOffset = center[0][0] - center[1][0];
        xOffset = classicXOffset;
      }
      //}
      hotend_offset[X_AXIS][1] += xOffset + piezoXoffset;
      hotend_offset[Y_AXIS][1] += yOffset + piezoYoffset;
      
      SERIAL_ECHOLNPAIR("T1 offset X: ", hotend_offset[X_AXIS][1]);
      SERIAL_ECHOLNPAIR("T1 offset Y: ", hotend_offset[Y_AXIS][1]);

      if (xOffset < -5 || xOffset > 5) {
        if(!errorDescribed){
          SERIAL_ECHOPGM("G402 XYCalibrationInfo: {\"type\": \"offset_too_big\", \"tool\": \"");
          SERIAL_ECHOPAIR("T",active_extruder);
          SERIAL_ECHOPGM("\", \"axis\":\"X\",\"");
          SERIAL_ECHOPAIR("x_offset\":\"",xOffset);
          SERIAL_ECHOLNPGM("\"}");
          SERIAL_ECHOLNPGM("XYCalibration: offsetTooBig");
          errorDescribed=true;
        }
      } else if (yOffset < -5 || yOffset > 5) {
        if(!errorDescribed){
          SERIAL_ECHOPGM("G402 XYCalibrationInfo: {\"type\": \"offset_too_big\", \"tool\": \"");
          SERIAL_ECHOPAIR("T",active_extruder);
          SERIAL_ECHOPGM("\", \"axis\":\"Y\",\"");
          SERIAL_ECHOPAIR("y_offset\":\"",yOffset);
          SERIAL_ECHOLNPGM("\"}");
          SERIAL_ECHOLNPGM("XYCalibration: offsetTooBig");
          errorDescribed=true;
        }
      } else {
        SERIAL_ECHOLNPGM("XYCalibration: noError");
        SERIAL_ECHOPGM("G402 XY_PIEZO_CALIBRATION_OK");
        if(mode != 3){//mode==2
          SERIAL_ECHOPAIR(" OFFSET_X ", hotend_offset[X_AXIS][1]);
          SERIAL_ECHOLNPAIR(" OFFSET_Y ", hotend_offset[Y_AXIS][1]);
        } else {//mode==3
          SERIAL_ECHOPAIR(" OFFSET_X ", hotend_offset[X_AXIS][1]);
          SERIAL_ECHOPAIR(" OFFSET_Y ", hotend_offset[Y_AXIS][1]);
          SERIAL_ECHOLNPAIR(" RABBIT_OFFSET_X ", rabbitXOffset);
        }
      }
      delete diffsCalc;
      diffsCalc=NULL;
    } else {
      current_position[Z_AXIS] = 2;
      planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
      planner.synchronize();

      if(anglesDec[0] != 0){
        if(!errorDescribed){
          SERIAL_ECHOPGM("G402 XYCalibrationInfo: {\"type\": \"bad_angle_calc\", \"tool\": \"");
          SERIAL_ECHOPAIR("T",active_extruder);
          SERIAL_ECHOLNPGM("\", \"more_info\":\"rabbit_axis internal iterations limit reached.\"}");
          SERIAL_ECHOLNPGM("XYCalibration: badAngleCalc");
          errorDescribed=true;
        }
      }
    }
  } else {
    current_position[Z_AXIS] = 2;
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
    planner.synchronize();

    current_position[X_AXIS] = -53.50;
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
    planner.synchronize();

    if(anglesDec[0] != 0){
      if(!errorDescribed){
        SERIAL_ECHOPGM("G402 XYCalibrationInfo: {\"type\": \"bad_angle_calc\", \"tool\": \"");
        SERIAL_ECHOPAIR("T",active_extruder);
        SERIAL_ECHOLNPGM("\", \"more_info\":\"rabbit_axis internal iterations limit reached.\"}");
        SERIAL_ECHOLNPGM("XYCalibration: badAngleCalc");
        errorDescribed=true;
      }
    }
  }
  endstops.enable(true);
  //SELECT TOOL 0
  tool_change(0);

  return !errorDescribed;
  //return codeError == NULL || strlen(codeError) <= 0;
}

inline bool GcodeSuite::classic_axis_movements(float xPos, float yPos, AxisEnum currentAxis, float* points, bool* success, uint8_t tool) {

  feedrate_mm_s = 5;
  
  for (uint8_t i = 0; i < 2; i++) {
    //Go to hole center
    current_position[X_AXIS] = xPos;
    current_position[Y_AXIS] = yPos;
    current_position[Z_AXIS] = -1;
    
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], feedrate_mm_s,active_extruder);
    planner.synchronize();

    destination[X_AXIS] = xPos;
    destination[Y_AXIS] = yPos;

    //Load in 'destination' the direction of the next movement
    if (i!=1) {
      destination[currentAxis] += 7.5;          
    } else {
      destination[currentAxis] -= 7.5;  
    }

    setup_for_endstop_or_probe_move();

    // If G40 fails throw an error
    if (G40_run_probe(xPos, yPos)) {
      //points[i+tool*2] = current_position[currentAxis];
      points[i] = current_position[currentAxis];
    } else {
      *success = false;
      endstops.enable(false);
      current_position[Z_AXIS] = 38;
      planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
      planner.synchronize();
      
      if(!errorDescribed){
        SERIAL_ECHOPGM("G402 XYCalibrationInfo: {\"type\": \"missed_signal\", \"tool\": \"");
        SERIAL_ECHOPAIR("T",active_extruder);
        if(currentAxis != X_AXIS){
          if(destination[currentAxis] < 0){
            SERIAL_ECHOPGM("\",\"direction\":\"back\"");
          } else {
            SERIAL_ECHOPGM("\",\"direction\":\"front\"");
          }
          SERIAL_ECHOLNPGM(",\"axis\":\"Y\"}");
        } else {
          if(destination[currentAxis] < 0){
            SERIAL_ECHOPGM("\",\"direction\":\"left\"");
          } else {
            SERIAL_ECHOPGM("\",\"direction\":\"right\"");
          }
          SERIAL_ECHOLNPGM(",\"axis\":\"X\"}");
        }
        SERIAL_ECHOLNPGM("XYCalibration: missedSignal");
        errorDescribed=true;
      }
      return false; //Failed
    }
    clean_up_after_endstop_or_probe_move();
  }
  G40_raisingBedSafely = false;
  return true; //Success
}

inline void GcodeSuite::squareDetector(float rightDispl, float xPosEdge, float yPosEdge, float zPosEdge){
  bool isSquare = false;
  float squareTolerance = 0.15;
  float points[4];
  points[0] = 0.0;
  points[1] = 0.0;
  points[2] = 0.0;
  points[3] = 0.0;

  float dims[3] = {0.0,0.0,0.0};

  isSquareMovements(points,dims,0,rightDispl,&isSquare,squareTolerance);

  for(uint8_t i=1; i<3; i++){
    isSquareMovements(points,dims,i,rightDispl,&isSquare,squareTolerance);
  }

  SERIAL_ECHOLNPAIR("isSquare = ",isSquare);

  current_position[X_AXIS] = xPosEdge;
  current_position[Y_AXIS] = yPosEdge;
  current_position[Z_AXIS] = zPosEdge;

  planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
  planner.synchronize();
}

inline bool GcodeSuite::rabbit_axis(float xPos, float yPos, AxisEnum currentAxis, float* x, uint8_t iterations, uint8_t tool, float* anglesDec, float* xHolePositionT0, float* yHolePositionT0, uint8_t mode) {

  float x1,z1,x2,z2;
  float lastZ0 = 100;
  float rightDispl = 1.0;
  float xPosEdge, yPosEdge, zPosEdge;
  float angleRangeDec[2] = {-40,-60};
  float normalEdgeRepositioningStep = 0.3;
  float mmRepositioningHoleFinder = 5.5;
  uint8_t angleRetries = 3;

  bool holeFound = rabbit_hole_detector(xPos,yPos,iterations,tool,rightDispl,&xPosEdge,&yPosEdge,&zPosEdge,&lastZ0,mode);
  if(!holeFound){
    errorDescribed = false;
    *yHolePositionT0 = yPos-mmRepositioningHoleFinder;
    holeFound = rabbit_hole_detector(xPos,*yHolePositionT0,iterations,tool,rightDispl,&xPosEdge,&yPosEdge,&zPosEdge,&lastZ0,mode);
  }

  bool anglesToReturn = true;

  if(holeFound){
    float steppingDistance = 0.3;
    float jumpDistance = 0.9;

    boolean angleSuccess = false;

    for(uint8_t i=0; i<angleRetries && !angleSuccess; i++){
      
      x1 = current_position[currentAxis];
      z1 = current_position[Z_AXIS];

      if(!invisible_touch(destination[X_AXIS],destination[Y_AXIS],currentAxis,jumpDistance)){
        if(!errorDescribed){
          SERIAL_ECHOPGM("G402 XYCalibrationInfo: {\"type\": \"missed_signal\", \"tool\": \"");
          SERIAL_ECHOPAIR("T",active_extruder);
          SERIAL_ECHOLNPGM("\", \"more_info\":\"missed sIgnal got while rabbit axis movements.\"}");
          SERIAL_ECHOLNPGM("XYCalibration: missedSignal");
          errorDescribed=true;
        }
        return false; //Failed
      }

      x2 = current_position[currentAxis];
      z2 = current_position[Z_AXIS];

      float m = (z2-z1)/(x2-x1);
      *x = (lastZ0-z1/m)+x1;

      anglesDec[i] = atan(m)*180/PI;
      
      //SERIAL_ECHOLNPAIR("lastZ0= ",lastZ0);
      //SERIAL_ECHOLNPAIR("x1= ",x1);
      //SERIAL_ECHOLNPAIR("z1= ",z1);
      //SERIAL_ECHOLNPAIR("x2= ",x2);
      //SERIAL_ECHOLNPAIR("z2= ",z2);
      //SERIAL_ECHOLNPAIR("m= ",m);
      //SERIAL_ECHOLNPAIR("x= ",*x);

      angleSuccess = anglesDec[i] <= angleRangeDec[0] && anglesDec[i] >= angleRangeDec[1];

      if(!angleSuccess){//EXTRUDER RE-POSITIONING
        current_position[Z_AXIS] = 2;
        planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
        planner.synchronize();

        current_position[X_AXIS] = xPosEdge - steppingDistance*2;
        current_position[Y_AXIS] = current_position[Y_AXIS]+normalEdgeRepositioningStep;
        planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
        planner.synchronize();

        holeFound = hole_finder(current_position[X_AXIS],current_position[Y_AXIS],X_AXIS,iterations,&lastZ0,steppingDistance,mode);
      }
    }
    if(tool <= 0){
      *xHolePositionT0 = xPosEdge;
    }
    holeFound = angleSuccess;
    anglesToReturn = true;
  
  } else {
    if(!errorDescribed/*codeError != NULL && (strlen(codeError) <= 0)*/){
      //if(!errorDescribed){
        SERIAL_ECHOPGM("G402 XYCalibrationInfo: {\"type\": \"hole_not_found\", \"tool\": \"");
        SERIAL_ECHOPAIR("T",active_extruder);
        SERIAL_ECHOLNPGM("\", \"more_info\":\"rabbit_hole_detector did not find the hole.\"}");
        SERIAL_ECHOLNPGM("XYCalibration: holeNotFound");
        errorDescribed=true;
      //}
    }
    anglesToReturn = false;
  }
  
  if(anglesToReturn){
    SERIAL_ECHOPAIR("G402 T",tool);
    SERIAL_ECHOPGM(": ANGLES_DEC: [");
    String reason = "";
    reason += anglesDec[0];
    reason += ",";
    reason += anglesDec[1];
    reason += ",";
    reason += anglesDec[2];
    reason += "]";
    SERIAL_ECHOLN(reason);
  }

  return holeFound || !(mode!=3);//holeFound || mode==3
}

inline bool GcodeSuite::rabbit_hole_detector(float centerXPos, float centerYPos, uint8_t iterations, uint8_t tool, float rightDispl, float* xPosEdge, float* yPosEdge, float* zPosEdge, float* lastZ0, uint8_t mode) {

  int octagonSize[2]={18,10};
  int squareSize[2]={8,8};
  float securityDistance = 4.0;
  float jumpDistance = 0.9;
  //float zDisplReposition = 0.5;

  float beginLeftXCoord = tool<=0?centerXPos-((max(octagonSize[0],squareSize[0])/2)+securityDistance):centerXPos;

  current_position[X_AXIS] = beginLeftXCoord;
  current_position[Y_AXIS] = centerYPos;

  planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
  planner.synchronize();
  //move to left of hole

  bool holeFound = hole_finder(beginLeftXCoord,centerYPos,X_AXIS,iterations,&*lastZ0,jumpDistance,mode);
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

    current_position[Z_AXIS] = *lastZ0;//+zDisplReposition;
    planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], MMM_TO_MMS(6000),active_extruder);
    planner.synchronize();
    /*if(!invisible_touch(current_position[X_AXIS],current_position[Y_AXIS],X_AXIS,0)){
      return false; //Failed
    }*/
    //goes to previous position before jumping

    holeFound = hole_finder(beginLeftXCoord,centerYPos,X_AXIS,iterations,&*lastZ0,steppingDistance,mode);
  
    *xPosEdge = current_position[X_AXIS];
    *yPosEdge = current_position[Y_AXIS];
    *zPosEdge = current_position[Z_AXIS];

    if(!holeFound){
      return false;
    }
  } else {
    return false;
  }
  return true;
}

inline bool GcodeSuite::hole_finder(float xPos, float yPos, AxisEnum currentAxis, uint8_t iterations, float* lastZ0, float jumpDist, uint8_t mode) {

  planner.buffer_line(current_position[X_AXIS],current_position[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], feedrate_mm_s,active_extruder);
  planner.synchronize();

  destination[X_AXIS] = current_position[X_AXIS];
  destination[Y_AXIS] = current_position[Y_AXIS];
  destination[Z_AXIS] = current_position[Z_AXIS]-4;

  current_position[Z_AXIS] = 0;
  
  planner.buffer_line(destination[X_AXIS],destination[Y_AXIS],current_position[Z_AXIS],current_position[E_AXIS], feedrate_mm_s,active_extruder);
  planner.synchronize();

  SYNC_PLAN_POSITION_KINEMATIC();

  float z0;
  float tolerance = 0.05;
  

  if(!invisible_touch(xPos, yPos, currentAxis,jumpDist)){
    if(!errorDescribed){
      SERIAL_ECHOPGM("G402 XYCalibrationInfo: {\"type\": \"missed_signal\", \"tool\": \"");
      SERIAL_ECHOPAIR("T",active_extruder);
      SERIAL_ECHOLNPGM("\", \"more_info\":\"missed siGnal got while rabbit axis movements.\"}");
      SERIAL_ECHOLNPGM("XYCalibration: missedSignal");
      errorDescribed=true;
    }
    return false; //Failed
  }

  z0 = current_position[Z_AXIS];

  for (uint8_t i = 0; i < iterations+4; i++) {

    destination[Z_AXIS] = 1;
    planner.buffer_line(destination[X_AXIS],destination[Y_AXIS],destination[Z_AXIS],current_position[E_AXIS], feedrate_mm_s,active_extruder);
    planner.synchronize();
    
    if(!invisible_touch(destination[X_AXIS],destination[Y_AXIS],currentAxis,jumpDist)){
      if(!errorDescribed){
        SERIAL_ECHOPGM("G402 XYCalibrationInfo: {\"type\": \"missed_signal\", \"tool\": \"");
        SERIAL_ECHOPAIR("T",active_extruder);
        SERIAL_ECHOLNPGM("\", \"more_info\":\"missed siGnal got while rabbit axis movements.\"}");
        SERIAL_ECHOLNPGM("XYCalibration: missedSignal");
        errorDescribed=true;
      }
      return false; //Failed
    }

    if(current_position[Z_AXIS] >= (z0+tolerance)){
      if(mode != 3){
        if(!errorDescribed){
          SERIAL_ECHOPGM("G402 XYCalibrationInfo: {\"type\": \"dirty_bed\", \"tool\": \"");
          SERIAL_ECHOPAIR("T",active_extruder);
          SERIAL_ECHOLNPGM("\", \"more_info\":\"Iterations limit reached.\"}");
          SERIAL_ECHOLNPGM("XYCalibration: dirtyBed");
          errorDescribed=true;
        }
        return false;
      } else {
        if(!errorDescribed){
          SERIAL_ECHOPGM("G402 XYCalibrationInfo: {\"type\": \"dirty_bed\", \"tool\": \"");
          SERIAL_ECHOPAIR("T",active_extruder);
          SERIAL_ECHOLNPGM("\", \"more_info\":\"Iterations limit reached. Calibration mode:3(Turned Piezo); so calibration continued.\"}");
          SERIAL_ECHOLNPGM("XYCalibration: dirtyBed");
        }
      }
    }

    if(abs(current_position[Z_AXIS] - z0)>tolerance){
      return true;
    } else {
      *lastZ0 = current_position[Z_AXIS];
    }
  }
  
  if(!errorDescribed){
    SERIAL_ECHOPGM("G402 XYCalibrationInfo: {\"type\": \"hole_not_found\", \"tool\": \"");
    SERIAL_ECHOPAIR("T",active_extruder);
    SERIAL_ECHOLNPGM("\", \"more_info\":\"Iterations limit reached.\"}");
    SERIAL_ECHOLNPGM("XYCalibration: holeNotFound");
    errorDescribed=true;
  }
  return false;
}

inline bool GcodeSuite::invisible_touch(float xPos, float yPos, AxisEnum axis, float displ){
  G40_endstop_hit = false;
  set_destination_from_current();
  destination[axis] += displ;
  destination[Z_AXIS] += 0.5;
  endstops.enable(false);
  planner.buffer_line(destination[X_AXIS],destination[Y_AXIS],destination[Z_AXIS],current_position[E_AXIS],feedrate_mm_s,active_extruder);

  destination[axis] += 0.01;
  destination[Z_AXIS] -= 2;

  // Wait piezo sensor idle
  safe_delay(2000);
  planner.synchronize();
  endstops.enable(true);
  G40_move = true;
  planner.buffer_line(destination[X_AXIS],destination[Y_AXIS],destination[Z_AXIS],current_position[E_AXIS],feedrate_mm_s,active_extruder);
  planner.synchronize();
  G40_move = false;

  set_current_from_steppers_for_axis(ALL_AXES);
  SYNC_PLAN_POSITION_KINEMATIC();

  return G40_endstop_hit;
}