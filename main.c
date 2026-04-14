#include <RobotDrivers.h>

/*
 * Entry point.
 * Stops the watchdog, brings up peripherals, then runs the sensor/navigation
 * loop forever. Button state is polled here so the ISR stays tiny.
 *
 * S1: cycles through menu options (wall side toggle, mute, start).
 * S2: hard stop. Cuts motors and kills the motor LEDs.
 */

#define Button_S1 1
#define Button_S2 2

#define TXD2_READY (UCA2IFG & UCTXIFG)

uint8_t linea = 0;
uint8_t estado = 0;
uint8_t estado_anterior = 8;   // init to something != 0/1/2 so first loop is a no-op
bool sentido = true;
bool start = false;
bool aux = true;
bool aux2 = true;

void main(void)
{
    // WDT off. Long blocking UART reads would trip it otherwise.
    WDT_A->CTL = WDT_A_CTL_PW | WDT_A_CTL_HOLD;

    init();

    struct RxReturn estructura;
    uint8_t selected = 0;

    do
    {
        // Poll IR sensors then decide what to do with the reading.
        estructura = leerSensor();
        robotRoute(estructura);

        // Button handling. Only act on edge (state changed since last tick).
        if (estado_anterior != estado)
        {
            estado_anterior = estado;

            switch (estado)
            {
            case Button_S1:
                // Option 1: flip which wall we're hugging.
                if (selected == 1)
                {
                    if (aux)
                    {
                        aux = false;
                        setWall(WALL_I);
                    }
                    else
                    {
                        aux = true;
                        setWall(WALL_D);
                    }
                }

                // Option 2: mute/unmute (hook for buzzer, not wired yet).
                if (selected == 2)
                {
                    aux2 = !aux2;
                }

                // Option 3: arm the robot.
                if (selected == 3)
                {
                    start = true;
                }
                break;

            case Button_S2:
                // Emergency stop. Reset menu state too.
                selected = 0;
                start = false;

                if (!start)
                {
                    stopMovimientoRobot();
                    apagarLedsMotor();
                }
                break;
            }
        }
    }
    while (1);
}
