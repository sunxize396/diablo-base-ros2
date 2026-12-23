// Offline ABI/wire check against the original L-SY packed structures. No I/O to hardware.
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "joint_ctrl_protocol.h"

static uint16_t crc16(const uint8_t* data, size_t size) {
  uint16_t crc = 0;
  for (size_t i=0;i<size;++i) {
    crc ^= data[i];
    for (int bit=0;bit<8;++bit) crc = (crc>>1) ^ ((crc&1)?0xA001:0);
  }
  return crc;
}
static void print_hex(const void* data, size_t size) {
  const auto* bytes = static_cast<const uint8_t*>(data);
  for (size_t i=0;i<size;++i) std::printf("%02x",bytes[i]);
}
int main() {
  static_assert(sizeof(uart_packet_t)==65,"feedback ABI size");
  static_assert(sizeof(motor_torque_t)==18,"torque ABI size");
  static_assert(sizeof(OSDK_Uart_Header_t)==12,"mode header ABI size");
  OSDK_Uart_Header_t header{};
  header.SOF=0xAC; header.LEN=10; header.VERSION=10; header.SESSION=10; header.ACK=1;
  motor_torque_t command{};
  command.header=static_cast<int16_t>(0xBBAA); command.frame_cnt=42;
  command.left_hip_tor=static_cast<int16_t>(0.0f*655.34f);
  command.left_knee_tor=static_cast<int16_t>(0.1f*655.34f);
  command.left_wheel_tor=static_cast<int16_t>(-0.1f*655.34f);
  command.right_hip_tor=static_cast<int16_t>(1.0f*655.34f);
  command.right_knee_tor=static_cast<int16_t>(-1.0f*655.34f);
  command.right_wheel_tor=static_cast<int16_t>(26.0f*655.34f);
  command.CRC16=static_cast<int16_t>(crc16(reinterpret_cast<const uint8_t*>(&command),sizeof(command)-2));
  std::printf("{\n  \"feedback_size\": %zu,\n  \"torque_size\": %zu,\n  \"mode_header_size\": %zu,\n  \"mode_header_hex\": \"",sizeof(uart_packet_t),sizeof(motor_torque_t),sizeof(OSDK_Uart_Header_t));
  print_hex(&header,sizeof(header));
  std::printf("\",\n  \"sample_torque_hex\": \""); print_hex(&command,sizeof(command));
  std::printf("\"\n}\n");
  return 0;
}
