#ifndef LOGIC_ANALYZER_USB_H
#define LOGIC_ANALYZER_USB_H

#include <stdbool.h>
#include <stdint.h>

/* Host-to-device command types. */
#define LOGIC_USB_CMD_PING        0x01U
#define LOGIC_USB_CMD_CONFIG      0x02U
#define LOGIC_USB_CMD_START       0x03U
#define LOGIC_USB_CMD_STOP        0x04U
#define LOGIC_USB_CMD_GET_STATUS  0x05U
#define LOGIC_USB_CMD_SET_MODE     0x06U

/* Device-to-host packet types. */
#define LOGIC_USB_MSG_ACK         0x80U
#define LOGIC_USB_MSG_NACK        0x81U
#define LOGIC_USB_MSG_STATUS      0x82U
#define LOGIC_USB_MSG_SAMPLES     0x90U

#define LOGIC_USB_MODE_ANALOG     0U
#define LOGIC_USB_MODE_DIGITAL    1U

typedef struct
{
  uint32_t sample_rate_hz;
  uint32_t sample_count;
  uint16_t channel_mask;
} LogicAnalyzerUsbConfig;

void LogicAnalyzerUsb_Init(void);
void LogicAnalyzerUsb_Process(void);
void LogicAnalyzerUsb_OnReceive(const uint8_t *data, uint32_t length);
void LogicAnalyzerUsb_OnTransmitComplete(void);

bool LogicAnalyzerUsb_IsCaptureRequested(void);
uint8_t LogicAnalyzerUsb_GetCaptureMode(void);
const LogicAnalyzerUsbConfig *LogicAnalyzerUsb_GetConfig(void);
bool LogicAnalyzerUsb_SendSamples(const uint8_t *data, uint16_t length);

#endif /* LOGIC_ANALYZER_USB_H */
