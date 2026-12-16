/**
 * @file Process_BLE_UART_Data.h
 * @brief Runs a motion command from a text message received over Bluetooth.
 *
 * Messages (not case-sensitive, ended by a line feed):
 *
 *   SQUARE        square, side BLE_SQUARE_SIDE_MM
 *   TRIANGLE      equilateral triangle, side BLE_TRIANGLE_SIDE_MM
 *   CIRCLE        circle, radius BLE_CIRCLE_RADIUS_MM
 *   T X           turn X degrees in place (left positive)
 *   TNM X Y       turn X degrees, then drive straight Y mm
 *   STOP          cancel any move and stop the motors (only seen while idle)
 *   RGB LED GREEN / RGB LED OFF
 *
 * The three shape sizes are constants at the top of Process_BLE_UART_Data.c.
 *
 * Call Motion_Init(&Cycle_Count) once in main(), after the 100 Hz control ISR
 * is running, before the first message is processed.
 *
 * @author John Lacebal
 */

#ifndef INC_PROCESS_BLE_UART_DATA_H_
#define INC_PROCESS_BLE_UART_DATA_H_

/**
 * @brief Match a received message against the keywords above and run the
 *        command. Unknown messages print "BLE UART Command Not Found" and send
 *        "UNKNOWN COMMAND" back over Bluetooth.
 * @param BLE_UART_Buffer  the null-terminated message, for example the buffer
 *                         filled by BLE_UART_InString(). It is converted to
 *                         upper case in place.
 * @note Motion commands block until the move ends, which can take tens of
 *       seconds. The function prints and sends a result line when it finishes.
 * @return none
 */
void Process_BLE_UART_Data(char BLE_UART_Buffer[]);

#endif /* INC_PROCESS_BLE_UART_DATA_H_ */


