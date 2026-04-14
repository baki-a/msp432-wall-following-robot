#ifndef ROBOTDRIVERS_H_
#define ROBOTDRIVERS_H_

#include <msp432p401r.h>
#include <stdio.h>
#include <stdint.h>
#include "lib_PAE.h"


// Dynamixel / motor command constants
#define MOTOR_2     2
#define MOTOR_3     3
#define WRITE       0x03
#define READ        0x02
#define UP          1
#define DOWN        5
#define MAXSPEED    0xA0
#define MINSPEED    0x70
#define MOVER_MOTOR 0x20     // Dynamixel control-table address: move + speed
#define LED_MOTOR   0x19     // Dynamixel control-table address: LED

// IR sensor addresses on the CM-510 controller (addr 100 over Dynamixel bus)
#define SENSOR_100  100
#define IR_CENTRAL  0x1B
#define IR_IZQ      0x1A
#define IR_DRC      0x1C

// Speed scaling. The Dynamixel accepts 0..1023 but we cap lower to keep
// the robot controllable on tight corners.
#define SPEED_FACTOR 7
#define SPEED_CAP    400

// Minimal bool, since we're on bare metal and didn't want stdbool here.
typedef int bool;
#define true  1
#define false 0

// Which wall we're following.
#define WALL_I   0   // left
#define WALL_D   1   // right

#define MAXDIST  35
#define MINDIST  30


typedef uint8_t byte;
#define TXD2_2Y (UCA2IFG & UCTXIFG)

uint16_t speed;
bool     muteSound;
uint8_t  wall;
bool     direction;

// 16-byte Dynamixel status packet plus two flags set by the reader.
struct RxReturn {
    byte StatusPacket[16];
    bool timeout;
    bool eCheckSum;
};

uint16_t temps;
uint16_t DatoLeido_UART;
byte     Byte_Recibido;

// --- init ---
void init_recursos();
void init_Timers();
void init_interrupciones();
void init_UART(void);

// --- Dynamixel half-duplex UART ---
byte TxPacket(byte bID, byte bParameterLength, byte bInstruction, byte Parametros[16]);
struct RxReturn RxPacket(void);
void TxUAC2(byte bTxdData);
void Sentit_Dades_Rx(void);
void Sentit_Dades_Tx(void);
void EUSCIA2_IRQHandler(void);
uint32_t checkSum(byte packet[16], uint8_t length);
bool timeOut(uint32_t t);

// --- timers (busy-wait timeout used by RxPacket) ---
void Activa_TimerA1_TimeOut();
void Stop_Timeout();
void Reset_Timeout();
void Stop_Timeout_A0();
void Reset_Timeout_A0();
void TA1_0_IRQHandler(void);

// --- getters/setters ---
uint16_t getSpeed();
uint8_t  getWall();
bool     getDirection();

void setSpeed(uint16_t);
void setWall(uint8_t);
void setDirection(bool);
void setForward(bool);

// --- motor commands ---
void stopMovimientoRobot(void);
void encenderLedsMotor(bool, bool);
void apagarLedsMotor(void);
void moverRobot(bool forward, uint16_t speed);
void spinRobot(bool clockwise, uint16_t speed);
struct RxReturn leerSensor(void);

// Top-level init: clocks, GPIO, timers, UART, LCD, sensor threshold.
void init();

// One tick of the navigation state machine.
void robotRoute(struct RxReturn structure);

#endif /* ROBOTDRIVERS_H_ */
