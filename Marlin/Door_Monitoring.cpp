#include "MarlinConfig.h"

#if defined(BCN3D_MOD)

#include "Door_Monitoring.h"

Door_Monitoring door_monitor;

uint8_t Door_Monitoring::door_count = 0;
bool Door_Monitoring::door_state = false;
uint8_t Door_Monitoring::safe_stop_pinout = SAFE_STOP_PIN;

void Door_Monitoring::setup() {

	#define INIT_DOOR_PIN(P) pinMode(P, INPUT)

	INIT_DOOR_PIN(safe_stop_pinout);

}

void Door_Monitoring::report(){
	SERIAL_PROTOCOLPGM("door: ");
	SERIAL_PROTOCOLLN(Door_Monitoring::door_state);
}

void Door_Monitoring::updatePin(bool hasNewElectronics){
	if (hasNewElectronics) safe_stop_pinout = SAFE_STOP_PIN_PHERIPHERALS_BOARD;
	else safe_stop_pinout = SAFE_STOP_PIN;
}

#endif // BCN3D mod