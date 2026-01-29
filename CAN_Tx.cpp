// see blink.oil head of file for information about the compilation process.

#include "tpl_os.h"
#include "Arduino.h"
#include <SPI.h>

#include "./libs/mcp2515/mcp_can_dfs.h"
#include "./libs/mcp2515/mcp_canbus.h"

/* L298N pin mapping */
#define ENA 9
#define IN1 8
#define IN2 7
#define IN3 5
#define IN4 4
#define ENB 3

void runLeftMotor()
{
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
}

void stopLeftMotor()
{
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
}

void runRightMotor()
{
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
}

void stopRightMotor()
{
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
}


MCP_CAN CAN0(10);  // Set CS to pin 10

volatile bool can_ready = false;

void setup()
{	
	Serial.begin(115200);
    pinMode(ENA, OUTPUT);
    pinMode(ENB, OUTPUT);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);


    digitalWrite(ENA, HIGH);
    digitalWrite(ENB, HIGH);

	StartOS(OSDEFAULTAPPMODE);
}

//The TASK is activated by the alarm "periodicAl":
//* The alarm "periodicAl" is configured in the .oil file to activate task 
//"periodicTask" each 1000 pulses of counter SystemCounter.
//* The SystemCounter is the same as the systick used in Arduino, a tick each 1024us on a 16MHz arduino.
//* This task is periodic, with a period of 1024ms.
TASK(CAN_InitTask)
{
    // SPI.begin() is already called inside CAN0.begin(), so we don't need to call it here
    if (CAN0.begin(CAN_125KBPS) == CAN_OK)
    {
        can_ready = true;
        Serial.println("CAN_Tx init OK");
        Serial.print("can_ready set to: ");
        Serial.println(can_ready ? "true" : "false");
    }
    else
    {
        can_ready = false;
        Serial.println("CAN init FAIL");
    }

    TerminateTask();
}

TASK(CAN_TxTask)
{   

    if (!can_ready)
    {
        TerminateTask();
        return;
    }
    
    byte len;
    byte data[2];

    if (CAN0.checkReceive() == CAN_MSGAVAIL)
    {
        CAN0.readMsgBuf(&len, data);
        unsigned long canId = CAN0.getCanId();

        if (canId == 0x100 && len >= 2)
        {
            byte motorId = data[0];
            byte command = data[1];

            byte feedback[2];
            feedback[0] = motorId;

            if (motorId == 0x00) // Left motor
            {
                if (command == 0x01)
                {
                    digitalWrite(ENA, HIGH);
                    digitalWrite(IN1, HIGH);
                    digitalWrite(IN2, LOW);
                    digitalWrite(IN3, LOW);
                    digitalWrite(IN4, LOW);
                    feedback[1] = 0x01;
                }
                else
                {
                    stopLeftMotor();
                    feedback[1] = 0x00;
                }
            } else if (motorId == 0x01) // Right motor
            {
                if (command == 0x01)
                {
                    runRightMotor();
                    feedback[1] = 0x01;
                }
                else
                {
                    stopRightMotor();
                    feedback[1] = 0x00;
                }
            }

            CAN0.sendMsgBuf(0x200, 0, 2, feedback);
            Serial.println("Motor feedback sent");
            Serial.print("    Raw Data: [0x");
            Serial.print(feedback[0], HEX);
            Serial.print(", 0x");
            Serial.print(feedback[1], HEX);
            Serial.println("]");
            Serial.println("---------------------------------");
        }
    }

    TerminateTask();
}
