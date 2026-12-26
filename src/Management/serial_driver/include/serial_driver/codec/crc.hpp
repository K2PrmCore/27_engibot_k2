#pragma once

#include <cstdint>

namespace crc8
{
void Append_CRC8_Check_Sum(uint8_t * message, uint16_t length);
bool Verify_CRC8_Check_Sum(const uint8_t * message, uint16_t length);
uint8_t Get_CRC8_Check_Sum(const uint8_t * message, uint16_t length, uint8_t crc8);
}  // namespace crc8

namespace crc16
{
bool Verify_CRC16_Check_Sum(const uint8_t * message, uint32_t length);
void Append_CRC16_Check_Sum(uint8_t * message, uint32_t length);
uint16_t Get_CRC16_Check_Sum(const uint8_t * message, uint32_t length, uint16_t crc);
}  // namespace crc16
