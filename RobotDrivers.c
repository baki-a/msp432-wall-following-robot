#include <msp432p401r.h>
#include <RobotDrivers.h>
#include <stdio.h>
#include <stdint.h>
#include "lib_PAE.h"

// Navigation state. Kept module-local so the main loop can stay dumb.
volatile bool robot_stopped           = false;
static   bool wall_found              = false;
static   bool wall_search_complete    = false;
static   volatile uint8_t transition_state = 0; // 0 = hunting for wall, 1 = tracking wall
static   uint8_t spin_counter         = 0;      // cycles left in current spin; blocks new decisions
#define SPIN_THRESHOLD 10


// --- Wall-follow thresholds (tuned empirically on the PAE arena) ---
#define WALL_THRESHOLD   50   // target reading for the "correct" distance to the wall
#define WALL_MARGIN      45   // deadband around WALL_THRESHOLD where we just drive straight
#define FRONT_THRESHOLD  5    // any front reading >= this starts evasion
#define FRONT_WARNING    12   // medium urgency
#define FRONT_DANGER     20   // high urgency, turn hard
#define SAFETY_DISTANCE  30

// --- Corner / dead-end heuristics ---
#define CORNER_TURN_TIME    15   // how long to keep spinning when rounding a corner
#define DEADEND_THRESHOLD   35   // front reading that means "wall in our face, turn around"
#define WALL_LOST_THRESHOLD 20   // side reading below this = wall gone (outside corner)
#define TXD2_READY          (UCA2IFG & UCTXIFG)
#define AVOID_SPEED         512

/*
 * Section 1 - MSP432 peripheral bring-up.
 * Interrupts, timers, UART, LCD, buttons. Called once from init().
 */

void init_interrupciones(){
    // Enable Port 3/4/5 IRQs (NVIC lines 37, 38, 39 -> bits 5,6,7 of ISER[1])
    NVIC->ICPR[1] |= (BIT5 | BIT6 | BIT7);
    NVIC->ISER[1] |= (BIT5 | BIT6 | BIT7);
    // TimerA1 CCR0 (used as a UART timeout counter)
    NVIC->ICPR[0] |= (1 << (TA1_0_IRQn & 31));
    NVIC->ISER[0] |= (1 << (TA1_0_IRQn & 31));
    // EUSCI_A2 (Dynamixel UART)
    NVIC->ICPR[0] |= (1 << (EUSCIA2_IRQn & 31));
    NVIC->ISER[0] |= (1 << (EUSCIA2_IRQn & 31));
    __enable_interrupt();
}

void init_Timers(){
    TA1CTL   |= MC__STOP;
    TA1CCTL0 |= CCIE;
    TA1CCR0   = 24000;   // 1 ms at 24 MHz SMCLK, fine-grained enough for our timeout
    temps     = 0;
}

void init_UART(void){
    // Dynamixel bus: half-duplex, ~500 kbps, 8N1.
    UCA2CTLW0 |= UCSWRST;
    UCA2CTLW0 |= UCSSEL__SMCLK;
    UCA2MCTLW  = UCOS16;
    UCA2BRW    = 3;                   // 24 MHz / 3 / 16 ~= 500 kbps
    P3SEL0    |= BIT2 | BIT3;         // P3.2 RX, P3.3 TX
    P3SEL1    &= ~(BIT2 | BIT3);
    // P3.0 is the TX/RX direction pin for the half-duplex transceiver.
    P3SEL0   &= ~BIT0;
    P3SEL1   &= ~BIT0;
    P3DIR    |= BIT0;
    P3OUT    &= ~BIT0;                // default to RX
    UCA2CTLW0 &= ~UCSWRST;
    UCA2IE   |= UCRXIE;
}

void init_botons(void)
{
    // MK II on-board RGB LED
    P2DIR |= 0x50;   // P2.4 (G), P2.6 (R) outputs
    P5DIR |= 0x40;   // P5.6 (B) output
    P2OUT &= 0xAF;
    P5OUT &= ~0x40;

    // Auxiliary board: 8 debug LEDs on P7
    P7DIR |= 0xFF;
    P7OUT &= ~0xFF;

    // MK II S1 (P5.1) - rising edge, pullup already on PCB
    P5SEL0 &= ~0x02;
    P5SEL1 &= ~0x02;
    P5DIR  &= ~0x02;
    P5IES  &= ~0x02;
    P5IE   |=  0x02;
    P5IFG   = 0;

    // MK II S2 (P3.5) - rising edge
    P3SEL0 &= ~0x20;
    P3SEL1 &= ~0x20;
    P3DIR  &= ~0x20;
    P3IES  &= ~0x20;
    P3IE   |=  0x20;
    P3IFG   = 0;

    // Joystick directions on P4.1 / P4.5 / P4.7 (no on-board pullup, enable internal)
    P4DIR  &= ~(BIT1 + BIT5 + BIT7);
    P4SEL0 &= ~(BIT1 + BIT5 + BIT7);
    P4SEL1 &= ~(BIT1 + BIT5 + BIT7);
    P4REN  |=  (BIT1 + BIT5 + BIT7);
    P4OUT  |=  (BIT1 + BIT5 + BIT7);
    P4IE   |=  (BIT1 + BIT5 + BIT7);
    P4IES  &= ~(BIT1 + BIT5 + BIT7);
    P4IFG   = 0;

    // Joystick extras on P5.4 / P5.5
    P5DIR  &= ~(BIT4 + BIT5);
    P5SEL0 &= ~(BIT4 + BIT5);
    P5SEL1 &= ~(BIT4 + BIT5);
    P5IE   |=  (BIT4 + BIT5);
    P5IES  &= ~(BIT4 + BIT5);
    P5IFG   = 0;
}


void init_recursos(){
    init_ucs_24MHz();        // 24 MHz DCO, everything downstream assumes this
    init_botons();
    init_interrupciones();
    init_Timers();
    init_UART();
}

/*
 * Section 2 - Dynamixel packet I/O.
 * Protocol 1.0. Half-duplex on EUSCI_A2, direction flipped via P3.0.
 */

void Sentit_Dades_Rx(void){ P3OUT &= ~BIT0; }
void Sentit_Dades_Tx(void){ P3OUT |=  BIT0; }

void TxUAC2(byte bTxdData)
{
    while(!TXD2_READY);      // wait for TX buffer empty
    UCA2TXBUF = bTxdData;
}

// Build a Dynamixel packet and push it onto the bus.
// Packet format: 0xFF 0xFF ID LEN INSTR PARAM... CHKSUM
uint8_t TxPacket(uint8_t id, uint8_t paramLen, uint8_t instr, uint8_t p[16]){
    uint8_t TxBuf[32];
    uint8_t chk  = 0;
    uint8_t plen = paramLen + 2;   // LEN field = params + instr + checksum
    uint8_t i;

    Sentit_Dades_Tx();
    TxBuf[0] = 0xFF; TxBuf[1] = 0xFF;
    TxBuf[2] = id; TxBuf[3] = plen; TxBuf[4] = instr;
    for(i = 0; i < paramLen; i++){
        TxBuf[5 + i] = p[i];
    }
    // Checksum = ~(ID + LEN + INSTR + PARAMS) low byte
    for(i = 2; i < 5 + paramLen; i++){
        chk += TxBuf[i];
    }
    TxBuf[5 + paramLen] = ~chk;

    for(i = 0; i < 6 + paramLen; i++){
        TxUAC2(TxBuf[i]);
    }
    // Must wait for the shift register to drain before flipping direction,
    // otherwise the last byte gets chopped.
    while(UCA2STATW & UCBUSY);
    Sentit_Dades_Rx();
    return plen + 4;
}

// Read back a Dynamixel status packet. 1 ms timeout per byte.
struct RxReturn RxPacket(void){
    struct RxReturn R = {0};
    bool timeout = false;
    uint8_t count;

    Sentit_Dades_Rx();
    Activa_TimerA1_TimeOut();

    // First 4 bytes: 0xFF 0xFF ID LEN
    for(count = 0; count < 4; count++){
        Reset_Timeout();
        Byte_Recibido = false;
        while(!Byte_Recibido && !timeOut(1000));
        if(timeOut(1000)){ timeout = true; break; }
        R.StatusPacket[count] = DatoLeido_UART;
    }
    // Then LEN bytes of payload + checksum
    if(!timeout){
        uint8_t len = DatoLeido_UART;
        for(count = 0; count < len; count++){
            Reset_Timeout();
            Byte_Recibido = false;
            while(!Byte_Recibido && !timeOut(1000));
            if(timeOut(1000)){ timeout = true; break; }
            R.StatusPacket[4 + count] = DatoLeido_UART;
        }
        R.eCheckSum = (R.StatusPacket[3 + len] != (uint8_t)~checkSum(R.StatusPacket, len));
    }
    if(timeout) R.timeout = true;
    Stop_Timeout();
    return R;
}


uint32_t checkSum(uint8_t packet[16], uint8_t length){
    // Sum ID + LEN + INSTR/ERR + PARAMS. Caller inverts to compare.
    uint32_t sum = 0;
    uint8_t i;
    for(i = 2; i < (uint8_t)(length + 3); i++){
        sum += packet[i];
    }
    return sum;
}

bool timeOut(uint32_t t){ return temps >= t; }

void Activa_TimerA1_TimeOut() { TA1CTL |= MC_1; }

void Stop_Timeout(){
    TA1CTL &= ~MC_0;
    temps = 0;
}

void Reset_Timeout(){
    TA1CTL &= ~MC_0;
    temps = 0;
    TA1CTL |= MC_1;
}

void Stop_Timeout_A0(){
    TA0CTL &= ~MC_0;
    temps = 0;
}

void Reset_Timeout_A0(){
    TA0CTL &= ~MC_0;
    temps = 0;
    TA0CTL |= MC_1;
}

// TimerA1 CCR0 ISR - just a millisecond tick used by the Rx timeout.
void TA1_0_IRQHandler (void){
    TA1CCTL0 &= ~CCIE;
    temps++;
    TA1CCTL0 &= ~CCIFG;
    TA1CCTL0 |= CCIE;
}

// UART RX ISR - single-byte handoff to RxPacket via Byte_Recibido flag.
void EUSCIA2_IRQHandler(void)
{
    UCA2IE &= ~UCRXIE;
    DatoLeido_UART = UCA2RXBUF;
    Byte_Recibido  = true;
    UCA2IE |= UCRXIE;
}

// Full bring-up. Also pushes the IR threshold into the CM controller so
// that "obstacle detected" flags match what our code expects.
void init(){
    speed     = MINSPEED;
    wall      = WALL_D;       // default: hug the right wall
    direction = true;
    init_recursos();

    halLcdInit();

    halLcdClearScreen(0);
    halLcdPrintLine("PAE Project",       1, NORMAL_TEXT);
    halLcdPrintLine("-------------",     2, NORMAL_TEXT);
    halLcdPrintLine("Team Members:",     3, NORMAL_TEXT);
    halLcdPrintLine("Zakaria Ait Moha",  4, NORMAL_TEXT);
    halLcdPrintLine("Anass Baki",        5, NORMAL_TEXT);
    halLcdPrintLine("-------------",     6, NORMAL_TEXT);

    // Write IR obstacle-detect threshold to the CM controller (RAM addr 0x34).
    {
        uint8_t p[16];
        p[0] = 0x34;
        p[1] = WALL_THRESHOLD;
        TxPacket(100, 2, WRITE, p);
        RxPacket();
    }
}

/*
 * Section 3 - Navigation.
 * Simple hierarchical state machine:
 *   front obstacle  -> spin away (3 urgency levels)
 *   lost side wall  -> corner recovery (drive forward, then turn in)
 *   front blocked   -> dead-end recovery (180)
 *   otherwise       -> PD-ish proportional correction on the side sensor
 */

static uint8_t corner_detection_counter = 0;
static uint8_t wall_lost_counter        = 0;
static uint8_t prev_wall_sensor         = 0;
static bool    in_corner_recovery       = false;
static bool    in_deadend_recovery      = false;

void robotRoute(struct RxReturn estructura){
    // Status packet layout: [...4 header...] LEFT CENTER RIGHT
    uint8_t snsLeft   = estructura.StatusPacket[5];
    uint8_t snsCenter = estructura.StatusPacket[6];
    uint8_t snsRight  = estructura.StatusPacket[7];

    // Sensor for the wall we're currently tracking.
    uint8_t current_wall_sensor = (wall == WALL_I) ? snsLeft : snsRight;

    if(robot_stopped){
        stopMovimientoRobot();
        return;
    }

    // Don't reevaluate anything mid-spin; the motors need the full slice.
    if(spin_counter > 0){
        spin_counter--;
        return;
    }

    // Is there something wall-shaped on our tracking side?
    bool wall_present = (wall == WALL_I) ?
                        (snsLeft  >= WALL_THRESHOLD - WALL_MARGIN) :
                        (snsRight >= WALL_THRESHOLD - WALL_MARGIN);

    // --- Front obstacle avoidance (three urgency levels) ---
    static uint8_t danger_level = 0;   // 0=clear, 1=low, 2=med, 3=high

    if(snsCenter >= FRONT_DANGER) {
        danger_level = 3;
    } else if(snsCenter >= FRONT_WARNING) {
        danger_level = 2;
    } else if(snsCenter >= FRONT_THRESHOLD) {
        danger_level = 1;
    } else if(danger_level > 0 && spin_counter == 0) {
        // Only clear the flag after the evasive spin actually finished,
        // otherwise we bail out of the turn too early.
        danger_level = 0;
    }

    if(danger_level == 3) {
        // Emergency: hard, long spin away from the wall we're hugging.
        stopMovimientoRobot();
        spin_counter = SPIN_THRESHOLD * 3;
        if(wall == WALL_I) spinRobot(true,  speed * 1.5);
        else               spinRobot(false, speed * 1.5);
        transition_state = 1;
        return;
    }
    else if(danger_level == 2) {
        stopMovimientoRobot();
        spin_counter = SPIN_THRESHOLD * 2;
        if(wall == WALL_I) spinRobot(true,  speed * 1.2);
        else               spinRobot(false, speed * 1.2);
        transition_state = 1;
        return;
    }
    else if(danger_level == 1) {
        // Pre-emptive nudge. Short, normal-speed turn.
        stopMovimientoRobot();
        spin_counter = SPIN_THRESHOLD;
        if(wall == WALL_I) spinRobot(true,  speed);
        else               spinRobot(false, speed);
        transition_state = 1;
        return;
    }

    // --- Outside corner: side sensor dropped off a cliff ---
    if (transition_state == 1 &&
        current_wall_sensor < WALL_LOST_THRESHOLD &&
        prev_wall_sensor    > WALL_THRESHOLD)
    {
        in_corner_recovery = true;
        wall_lost_counter  = 0;
        prev_wall_sensor   = current_wall_sensor;
        moverRobot(true, speed);   // ease forward past the corner before turning
        return;
    }

    // Continuation of corner recovery across multiple ticks.
    if (in_corner_recovery) {
        wall_lost_counter++;

        if (wall_lost_counter < 3) {
            // Keep moving forward so we clear the corner.
            moverRobot(true, speed);
            return;
        } else if (wall_lost_counter < CORNER_TURN_TIME) {
            // Now rotate toward the wall side and hunt for it again.
            if (wall == WALL_I) spinRobot(false, speed);
            else                spinRobot(true,  speed);
            return;
        } else {
            if (current_wall_sensor > WALL_LOST_THRESHOLD) {
                // Got it back.
                in_corner_recovery = false;
                wall_lost_counter  = 0;
            } else if (wall_lost_counter > CORNER_TURN_TIME * 2) {
                // Give up and try the other side; wall may have vanished for real.
                in_corner_recovery = false;
                wall = (wall == WALL_I) ? WALL_D : WALL_I;
            }
        }
    }

    // --- Dead end: wall in front that didn't trip the urgent evasion ---
    if (transition_state == 1 && snsCenter > DEADEND_THRESHOLD && !in_deadend_recovery) {
        in_deadend_recovery = true;
        spin_counter = CORNER_TURN_TIME * 2;   // roughly 180 deg at these speeds
        if (wall == WALL_I) spinRobot(true,  speed * 1.2);
        else                spinRobot(false, speed * 1.2);
        return;
    } else if (in_deadend_recovery && spin_counter == 0) {
        in_deadend_recovery = false;
        // Swap tracking side - we just turned around, the wall is now on the other side.
        wall = (wall == WALL_I) ? WALL_D : WALL_I;
    }

    // --- State 0: no wall yet, cruise straight until we find one ---
    if(transition_state == 0){
        if(!wall_present){
            moverRobot(true, speed);
        } else {
            transition_state = 1;
            // fall through to wall-follow on the same tick
        }
    }

    // --- State 1: proportional correction to stay in the wall-follow band ---
    if(transition_state == 1){
        // Four zones: very close / a bit close / a bit far / very far
        #define VERY_CLOSE (WALL_THRESHOLD + WALL_MARGIN + 10)
        #define TOO_CLOSE  (WALL_THRESHOLD + WALL_MARGIN/2)
        #define TOO_FAR    (WALL_THRESHOLD - WALL_MARGIN/2)
        #define VERY_FAR   (WALL_THRESHOLD - WALL_MARGIN - 10)

        // After a hard correction spin we want one straight tick before
        // re-entering the controller, otherwise we oscillate.
        static bool post_turn = false;
        if(spin_counter > 0) {
            post_turn = true;
        } else if(post_turn && spin_counter == 0) {
            post_turn = false;
            moverRobot(true, speed);
            return;
        }

        if(wall == WALL_I) {
            if      (snsLeft >= VERY_CLOSE) { spin_counter = SPIN_THRESHOLD; spinRobot(true,  speed * 1.3); }
            else if (snsLeft >= TOO_CLOSE)  { spinRobot(true,  speed); }
            else if (snsLeft <= VERY_FAR)   { spin_counter = SPIN_THRESHOLD; spinRobot(false, speed * 1.3); }
            else if (snsLeft <= TOO_FAR)    { spinRobot(false, speed); }
            else                            { moverRobot(true, speed); }
        }
        else { // WALL_D
            if      (snsRight >= VERY_CLOSE) { spin_counter = SPIN_THRESHOLD; spinRobot(false, speed * 1.3); }
            else if (snsRight >= TOO_CLOSE)  { spinRobot(false, speed); }
            else if (snsRight <= VERY_FAR)   { spin_counter = SPIN_THRESHOLD; spinRobot(true,  speed * 1.3); }
            else if (snsRight <= TOO_FAR)    { spinRobot(true,  speed); }
            else                             { moverRobot(true, speed); }
        }
    }

    prev_wall_sensor = current_wall_sensor;
}


void setSpeed(uint16_t vel)    { speed = vel; }
void setWall(uint8_t right)    { wall  = right; }
void setDirection(bool direc)  { direction = direc; }

uint16_t getSpeed()     { return speed; }
uint8_t  getWall()      { return wall; }
bool     getDirection() { return direction; }

// Turn the per-motor status LEDs on. Handy for debugging which wheel is driving.
void encenderLedsMotor(bool rLed, bool lLed){
    byte parametros[16];
    parametros[0] = LED_MOTOR;
    parametros[1] = 1;

    if(rLed){ TxPacket(2, 2, WRITE, parametros); RxPacket(); }
    if(lLed){ TxPacket(3, 2, WRITE, parametros); RxPacket(); }
}

void apagarLedsMotor(void){
    byte parametros[16];
    parametros[0] = LED_MOTOR;
    parametros[1] = 0;

    TxPacket(2, 2, WRITE, parametros); RxPacket();
    TxPacket(3, 2, WRITE, parametros); RxPacket();
}

// Drive both wheels forward/backward. `speed` is the unscaled value; we
// multiply by SPEED_FACTOR and clamp to SPEED_CAP so callers don't have to.
void moverRobot(bool forward, uint16_t speed){
    byte parametros[16];
    parametros[0] = MOVER_MOTOR;

    uint16_t scaled = speed * SPEED_FACTOR;
    if (scaled > SPEED_CAP) scaled = SPEED_CAP;
    parametros[1] = (uint8_t)scaled;

    // Motors 2 and 3 are mirrored, so "forward" means opposite signs.
    parametros[2] = forward ? DOWN : UP;
    TxPacket(2, 3, WRITE, parametros); RxPacket();
    parametros[2] = forward ? UP : DOWN;
    TxPacket(3, 3, WRITE, parametros); RxPacket();
}

// Zero both motors. Not the same as setting speed=0 because this also
// clears the direction bit.
void stopMovimientoRobot(void){
    byte parametros[16];
    parametros[0] = MOVER_MOTOR;
    parametros[1] = 0;
    parametros[2] = 0;
    TxPacket(2, 3, WRITE, parametros); RxPacket();
    TxPacket(3, 3, WRITE, parametros); RxPacket();
}

// In-place turn. Only one wheel driven -> tighter radius than a differential spin.
void spinRobot(bool sentido, uint16_t speed){
    spin_counter = SPIN_THRESHOLD;

    // Stop first. Dynamixels don't like direction flips mid-motion.
    stopMovimientoRobot();

    byte parametros[16];
    parametros[0] = MOVER_MOTOR;

    // Bump the speed a bit during spins so the robot actually rotates instead
    // of stalling on carpet.
    uint16_t scaled = speed * SPEED_FACTOR * 1.5;
    if (scaled > SPEED_CAP) scaled = SPEED_CAP;
    parametros[1] = (uint8_t)scaled;

    if (sentido) {
        // Clockwise: only the left motor.
        parametros[2] = UP;
        TxPacket(3, 3, WRITE, parametros); RxPacket();
    } else {
        // Counterclockwise: only the right motor.
        parametros[2] = DOWN;
        TxPacket(2, 3, WRITE, parametros); RxPacket();
    }
}


// One round-trip to grab the 3 IR readings (L/C/R) from the CM controller.
struct RxReturn leerSensor(void){
    uint8_t params[16] = { 0x1A, 3 };
    TxPacket(100, 2, READ, params);
    return RxPacket();
}


// --- Port ISRs ---
// P5: joystick LEFT (P5.4) / RIGHT (P5.5) - flip which wall we hug.
void PORT5_IRQHandler(void){
    if(P5IFG & BIT4){
        setWall(WALL_I);
        P2OUT |=  BIT4;    // green
        P2OUT &= ~BIT6;
    }
    if(P5IFG & BIT5){
        setWall(WALL_D);
        P2OUT |=  BIT6;    // red
        P2OUT &= ~BIT4;
    }
    P5IFG &= ~(BIT4 | BIT5);
}

// P4: secondary joystick (same behavior as P5, no LED indication).
void PORT4_IRQHandler(void){
    if(P4IFG & BIT5){ setWall(WALL_I); }
    if(P4IFG & BIT7){ setWall(WALL_D); }
    P4IFG &= ~(BIT5 | BIT7);
}

// P3: S2 hard-stop toggle. Kills motion and lights LED1 on the aux board.
void PORT3_IRQHandler(void){
    if(P3IFG & BIT5){
        robot_stopped = !robot_stopped;

        if(robot_stopped){
            stopMovimientoRobot();
            P7OUT |= BIT0;
        } else {
            P7OUT &= ~BIT0;
        }
    }
    P3IFG &= ~BIT5;
}
