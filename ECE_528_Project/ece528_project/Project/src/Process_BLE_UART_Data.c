/**
 * @file Process_BLE_UART_Data.c
 * @brief Process_BLE_UART_Data(): runs a motion command from a text message sent by the app.
 *
 * Messages (not case-sensitive; the app must end each one with a line feed):
 *
 *   SQUARE        Motion_Square(BLE_SQUARE_SIDE_MM, ...)
 *   TRIANGLE      Motion_Triangle(BLE_TRIANGLE_SIDE_MM, ...)
 *   CIRCLE        Motion_Circle(BLE_CIRCLE_RADIUS_MM, ...)
 *   T X           Motion_Turn(X)                    X = angle in degrees, left positive
 *   TNM X Y       Motion_Turn_And_Drive(X, Y)       X = angle in degrees, Y = distance in mm
 *   RGB LED GREEN / RGB LED OFF      (kept from the original function)
 *
 * Examples: "square", "T 90", "T -45", "TNM 90 500". Parentheses and commas
 * around the numbers are ignored, so "T (90)" and "TNM (90) (500)" also work.
 *
 * The first word of the message must match a keyword exactly. That is why the
 * match is done on whole words: "T" is also the first letter of TRIANGLE and TNM.
 *
 * The motion functions block until the move ends (up to tens of seconds). The
 * lab BLE driver has no receive buffer, so anything sent while the robot moves
 * is lost: wait for the reply before sending the next message.
 *
 * Needs, in main(): Motion_Init(&Cycle_Count) after the control ISR is running
 * (see Motion_Commands.h). Replace your Process_BLE_UART_Data() with the
 * functions below and add the includes.
 *
 * @author John Lacebal
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "../inc/BLE_UART.h"
#include "../inc/GPIO.h"
#include "../inc/MotionControls.h"


// Sizes used by the SQUARE, TRIANGLE and CIRCLE messages. Change them here.
#define BLE_SQUARE_SIDE_MM      600.0f
#define BLE_TRIANGLE_SIDE_MM    600.0f
#define BLE_CIRCLE_RADIUS_MM    300.0f
#define BLE_SHAPE_DIRECTION     MOTION_COUNTER_CLOCKWISE    // or MOTION_CLOCKWISE

// Copies the first word (letters only) into word[] and returns a pointer just past it
static char *Read_Word(char *text, char *word, size_t size)
{
    size_t length = 0;

    while (isspace((unsigned char)*text))
    {
        text++;
    }

    while (isalpha((unsigned char)*text))
    {
        if (length < (size - 1))
        {
            word[length] = *text;
            length++;
        }
        text++;
    }

    word[length] = 0;
    return text;
}

// Reads one number and moves the pointer past it. Spaces, parentheses and
// commas before the number are skipped. Returns 1 on success.
static uint8_t Parse_Number(char **text, float *value)
{
    char *end;

    while ((**text == ' ') || (**text == '\t') || (**text == '(') ||
           (**text == ')') || (**text == ','))
    {
        (*text)++;
    }

    float parsed = strtof(*text, &end);
    if (end == *text)
    {
        return 0;
    }

    *value = parsed;
    *text = end;
    return 1;
}

// Prints the result on the USB terminal and sends it back over Bluetooth
static void Report_Motion_Status(Motion_Status status)
{
    char reply[48];

    printf("Motion: %s\r\n", Motion_Status_Text(status));

    sprintf(reply, "%s\r\n", Motion_Status_Text(status));
    BLE_UART_OutString(reply);
}

static void Report_Usage(void)
{
    printf("Usage: T <deg>  or  TNM <deg> <mm>\r\n");
    BLE_UART_OutString("USAGE: T <deg> | TNM <deg> <mm>\r\n");
}

void Process_BLE_UART_Data(char BLE_UART_Buffer[])
{
    char word[12];
    char *arguments;
    float degrees;
    float distance_mm;

    // Match commands regardless of case (the phone keyboard may capitalize)
    for (char *c = BLE_UART_Buffer; *c; c++)
    {
        *c = (char)toupper((unsigned char)*c);
    }

    if (Check_BLE_UART_Data(BLE_UART_Buffer, "RGB LED GREEN"))
    {
        LED2_Output(RGB_LED_GREEN);
        return;
    }
    if (Check_BLE_UART_Data(BLE_UART_Buffer, "RGB LED OFF"))
    {
        LED2_Output(RGB_LED_OFF);
        return;
    }

    arguments = Read_Word(BLE_UART_Buffer, word, sizeof(word));

    if (strcmp(word, "SQUARE") == 0)
    {
        Report_Motion_Status(Motion_Square(BLE_SQUARE_SIDE_MM, BLE_SHAPE_DIRECTION));
    }
    else if (strcmp(word, "TRIANGLE") == 0)
    {
        Report_Motion_Status(Motion_Triangle(BLE_TRIANGLE_SIDE_MM, BLE_SHAPE_DIRECTION));
    }
    else if (strcmp(word, "CIRCLE") == 0)
    {
        Report_Motion_Status(Motion_Circle(BLE_CIRCLE_RADIUS_MM, BLE_SHAPE_DIRECTION));
    }
    else if (strcmp(word, "TNM") == 0)
    {
        if (Parse_Number(&arguments, &degrees) && Parse_Number(&arguments, &distance_mm))
        {
            Report_Motion_Status(Motion_Turn_And_Drive(degrees, distance_mm));
        }
        else
        {
            Report_Usage();
        }
    }
    else if (strcmp(word, "T") == 0)
    {
        if (Parse_Number(&arguments, &degrees))
        {
            Report_Motion_Status(Motion_Turn(degrees));
        }
        else
        {
            Report_Usage();
        }
    }
    else if (strcmp(word, "stop") == 0)
    {
        Nav_Abort();                // cancel any move and command zero speed
        WheelControl_Disable();     // the control ISR then stops the motors

        printf("Stopped\r\n");
        BLE_UART_OutString("STOPPED\r\n");
    }
    else
    {
        printf("BLE UART Command Not Found\r\n");
        BLE_UART_OutString("UNKNOWN COMMAND\r\n");
    }
}
