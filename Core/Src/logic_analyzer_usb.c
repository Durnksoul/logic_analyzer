#include "logic_analyzer_usb.h"

#include "usbd_cdc_if.h"

#include <string.h>

#define LOGIC_USB_SYNC_0          0xA5U
#define LOGIC_USB_SYNC_1          0x5AU
#define LOGIC_USB_RX_FIFO_SIZE    2048U
#define LOGIC_USB_MAX_PAYLOAD     480U
#define LOGIC_USB_TX_QUEUE_DEPTH  4U
#define LOGIC_USB_TEST_INTERVAL_MS 10U
#define LOGIC_USB_TEST_SAMPLE_SIZE 64U

typedef struct
{
  uint16_t length;
  uint8_t data[LOGIC_USB_MAX_PAYLOAD + 8U];
} LogicUsbTxSlot;

typedef enum
{
  RX_SYNC_0,
  RX_SYNC_1,
  RX_TYPE,
  RX_SEQUENCE,
  RX_LENGTH_LO,
  RX_LENGTH_HI,
  RX_CRC_LO,
  RX_CRC_HI,
  RX_PAYLOAD
} LogicUsbRxState;

static uint8_t rx_fifo[LOGIC_USB_RX_FIFO_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile uint8_t rx_overflow;

static LogicUsbTxSlot tx_queue[LOGIC_USB_TX_QUEUE_DEPTH];
static uint8_t tx_head;
static volatile uint8_t tx_tail;
static volatile uint8_t tx_count;
static volatile uint8_t tx_in_flight;

static LogicAnalyzerUsbConfig capture_config =
{
  .sample_rate_hz = 1000000U,
  .sample_count = 1024U,
  .channel_mask = 0xFFFFU
};
static volatile uint8_t capture_requested;
static uint8_t next_sequence;
static uint32_t test_stream_last_tick;
static uint32_t test_stream_counter;

static LogicUsbRxState rx_state;
static uint8_t rx_type;
static uint8_t rx_sequence;
static uint16_t rx_length;
static uint16_t rx_position;
static uint16_t rx_crc;
static uint16_t rx_received_crc;
static uint8_t rx_payload[LOGIC_USB_MAX_PAYLOAD];

static uint16_t crc16_update(uint16_t crc, uint8_t value)
{
  uint8_t bit;

  crc ^= (uint16_t)value << 8;
  for (bit = 0U; bit < 8U; bit++)
  {
    crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
  }
  return crc;
}

static uint16_t read_u16_le(const uint8_t *data)
{
  return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static uint32_t read_u32_le(const uint8_t *data)
{
  return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
         ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

static void write_u16_le(uint8_t *data, uint16_t value)
{
  data[0] = (uint8_t)value;
  data[1] = (uint8_t)(value >> 8);
}

static void write_u32_le(uint8_t *data, uint32_t value)
{
  data[0] = (uint8_t)value;
  data[1] = (uint8_t)(value >> 8);
  data[2] = (uint8_t)(value >> 16);
  data[3] = (uint8_t)(value >> 24);
}

static bool queue_packet(uint8_t type, uint8_t sequence, const uint8_t *payload, uint16_t length)
{
  LogicUsbTxSlot *slot;
  uint16_t crc = 0xFFFFU;
  uint16_t index;

  if ((length > LOGIC_USB_MAX_PAYLOAD) || (tx_count >= LOGIC_USB_TX_QUEUE_DEPTH))
  {
    return false;
  }

  slot = &tx_queue[tx_head];
  slot->data[0] = LOGIC_USB_SYNC_0;
  slot->data[1] = LOGIC_USB_SYNC_1;
  slot->data[2] = type;
  slot->data[3] = sequence;
  write_u16_le(&slot->data[4], length);
  crc = crc16_update(crc, type);
  crc = crc16_update(crc, sequence);
  crc = crc16_update(crc, (uint8_t)length);
  crc = crc16_update(crc, (uint8_t)(length >> 8));

  for (index = 0U; index < length; index++)
  {
    slot->data[6U + index] = payload[index];
    crc = crc16_update(crc, payload[index]);
  }

  write_u16_le(&slot->data[6U + length], crc);
  slot->length = (uint16_t)(length + 8U);
  tx_head = (uint8_t)((tx_head + 1U) % LOGIC_USB_TX_QUEUE_DEPTH);
  tx_count++;
  return true;
}

static void queue_ack(uint8_t command, uint8_t sequence)
{
  const uint8_t payload[2] = { command, 0U };
  (void)queue_packet(LOGIC_USB_MSG_ACK, sequence, payload, sizeof(payload));
}

static void queue_nack(uint8_t command, uint8_t sequence, uint8_t error)
{
  const uint8_t payload[2] = { command, error };
  (void)queue_packet(LOGIC_USB_MSG_NACK, sequence, payload, sizeof(payload));
}

static void queue_status(uint8_t sequence)
{
  uint8_t payload[12];

  payload[0] = capture_requested;
  payload[1] = 0U;
  write_u16_le(&payload[2], capture_config.channel_mask);
  write_u32_le(&payload[4], capture_config.sample_rate_hz);
  write_u32_le(&payload[8], capture_config.sample_count);
  (void)queue_packet(LOGIC_USB_MSG_STATUS, sequence, payload, sizeof(payload));
}

static void handle_packet(void)
{
  switch (rx_type)
  {
    case LOGIC_USB_CMD_PING:
      if (rx_length == 0U)
      {
        queue_ack(rx_type, rx_sequence);
      }
      else
      {
        queue_nack(rx_type, rx_sequence, 1U);
      }
      break;

    case LOGIC_USB_CMD_CONFIG:
      if (rx_length == 10U)
      {
        capture_config.sample_rate_hz = read_u32_le(&rx_payload[0]);
        capture_config.sample_count = read_u32_le(&rx_payload[4]);
        capture_config.channel_mask = read_u16_le(&rx_payload[8]);
        queue_ack(rx_type, rx_sequence);
      }
      else
      {
        queue_nack(rx_type, rx_sequence, 1U);
      }
      break;

    case LOGIC_USB_CMD_START:
      if (rx_length == 0U)
      {
        capture_requested = 1U;
        queue_ack(rx_type, rx_sequence);
      }
      else
      {
        queue_nack(rx_type, rx_sequence, 1U);
      }
      break;

    case LOGIC_USB_CMD_STOP:
      if (rx_length == 0U)
      {
        capture_requested = 0U;
        queue_ack(rx_type, rx_sequence);
      }
      else
      {
        queue_nack(rx_type, rx_sequence, 1U);
      }
      break;

    case LOGIC_USB_CMD_GET_STATUS:
      if (rx_length == 0U)
      {
        queue_status(rx_sequence);
      }
      else
      {
        queue_nack(rx_type, rx_sequence, 1U);
      }
      break;

    default:
      queue_nack(rx_type, rx_sequence, 2U);
      break;
  }
}

static void parse_byte(uint8_t value)
{
  switch (rx_state)
  {
    case RX_SYNC_0:
      if (value == LOGIC_USB_SYNC_0)
      {
        rx_state = RX_SYNC_1;
      }
      break;

    case RX_SYNC_1:
      rx_state = (value == LOGIC_USB_SYNC_1) ? RX_TYPE : RX_SYNC_0;
      break;

    case RX_TYPE:
      rx_type = value;
      rx_crc = crc16_update(0xFFFFU, value);
      rx_state = RX_SEQUENCE;
      break;

    case RX_SEQUENCE:
      rx_sequence = value;
      rx_crc = crc16_update(rx_crc, value);
      rx_state = RX_LENGTH_LO;
      break;

    case RX_LENGTH_LO:
      rx_length = value;
      rx_crc = crc16_update(rx_crc, value);
      rx_state = RX_LENGTH_HI;
      break;

    case RX_LENGTH_HI:
      rx_length |= (uint16_t)value << 8;
      rx_crc = crc16_update(rx_crc, value);
      rx_position = 0U;
      if (rx_length > LOGIC_USB_MAX_PAYLOAD)
      {
        rx_state = RX_SYNC_0;
      }
      else
      {
        rx_state = (rx_length == 0U) ? RX_CRC_LO : RX_PAYLOAD;
      }
      break;

    case RX_CRC_LO:
      rx_received_crc = value;
      rx_state = RX_CRC_HI;
      break;

    case RX_CRC_HI:
      rx_received_crc |= (uint16_t)value << 8;
      if (rx_crc == rx_received_crc)
      {
        handle_packet();
      }
      else
      {
        queue_nack(rx_type, rx_sequence, 3U);
      }
      rx_state = RX_SYNC_0;
      break;

    case RX_PAYLOAD:
      rx_payload[rx_position++] = value;
      rx_crc = crc16_update(rx_crc, value);
      if (rx_position == rx_length)
      {
        rx_state = RX_CRC_LO;
      }
      break;

    default:
      rx_state = RX_SYNC_0;
      break;
  }
}

void LogicAnalyzerUsb_Init(void)
{
  rx_head = 0U;
  rx_tail = 0U;
  rx_overflow = 0U;
  tx_head = 0U;
  tx_tail = 0U;
  tx_count = 0U;
  tx_in_flight = 0U;
  capture_requested = 0U;
  next_sequence = 0U;
  test_stream_last_tick = HAL_GetTick();
  test_stream_counter = 0U;
  rx_state = RX_SYNC_0;
}

void LogicAnalyzerUsb_OnReceive(const uint8_t *data, uint32_t length)
{
  uint32_t index;

  for (index = 0U; index < length; index++)
  {
    uint16_t next_head = (uint16_t)((rx_head + 1U) % LOGIC_USB_RX_FIFO_SIZE);
    if (next_head == rx_tail)
    {
      rx_overflow = 1U;
      break;
    }
    rx_fifo[rx_head] = data[index];
    rx_head = next_head;
  }
}

void LogicAnalyzerUsb_OnTransmitComplete(void)
{
  if (tx_in_flight != 0U)
  {
    tx_tail = (uint8_t)((tx_tail + 1U) % LOGIC_USB_TX_QUEUE_DEPTH);
    tx_count--;
    tx_in_flight = 0U;
  }
}

void LogicAnalyzerUsb_Process(void)
{
  while (rx_tail != rx_head)
  {
    uint8_t value = rx_fifo[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1U) % LOGIC_USB_RX_FIFO_SIZE);
    parse_byte(value);
  }

  if (rx_overflow != 0U)
  {
    rx_overflow = 0U;
    rx_state = RX_SYNC_0;
  }

  if ((tx_in_flight == 0U) && (tx_count != 0U))
  {
    LogicUsbTxSlot *slot = &tx_queue[tx_tail];
    if (CDC_Transmit_FS(slot->data, slot->length) == USBD_OK)
    {
      tx_in_flight = 1U;
    }
  }
}

void LogicAnalyzerUsb_RunTestStream(void)
{
  uint8_t sample[LOGIC_USB_TEST_SAMPLE_SIZE];
  uint32_t now;
  uint8_t index;

  if (capture_requested == 0U)
  {
    return;
  }

  now = HAL_GetTick();
  if ((uint32_t)(now - test_stream_last_tick) < LOGIC_USB_TEST_INTERVAL_MS)
  {
    return;
  }
  test_stream_last_tick = now;

  write_u32_le(sample, test_stream_counter);
  for (index = 4U; index < LOGIC_USB_TEST_SAMPLE_SIZE; index++)
  {
    sample[index] = (uint8_t)(test_stream_counter + index);
  }

  if (LogicAnalyzerUsb_SendSamples(sample, sizeof(sample)))
  {
    test_stream_counter++;
  }
}

bool LogicAnalyzerUsb_IsCaptureRequested(void)
{
  return capture_requested != 0U;
}

const LogicAnalyzerUsbConfig *LogicAnalyzerUsb_GetConfig(void)
{
  return &capture_config;
}

bool LogicAnalyzerUsb_SendSamples(const uint8_t *data, uint16_t length)
{
  if ((data == NULL) || (length == 0U) || (length > LOGIC_USB_MAX_PAYLOAD))
  {
    return false;
  }
  return queue_packet(LOGIC_USB_MSG_SAMPLES, next_sequence++, data, length);
}
