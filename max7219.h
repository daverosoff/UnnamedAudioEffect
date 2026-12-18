#pragma once
#ifndef MAX7219_H
#define MAX7219_H

#include "daisy_seed.h"

namespace daisy
{

/** @brief Driver for MAX7219 7-segment LED display controller
 *  @author Your Name
 *  @date 2026
 *  
 *  This driver controls a MAX7219-based 7-segment, 4-digit display
 *  via SPI interface.
 */
class Max7219
{
  public:
    Max7219() {}
    ~Max7219() {}

    /** Configuration structure for MAX7219 */
    struct Config
    {
        SpiHandle::Config::Peripheral periph; /**< SPI peripheral to use */
        Pin                           cs_pin; /**< Chip select pin */
        uint8_t                       brightness; /**< Display brightness (0-15) */
        uint8_t                       num_digits; /**< Number of digits (0-8) */

        // Config()
        // {
        //     periph     = SpiHandle::Config::Peripheral::SPI_1;
        //     cs_pin     = Pin(PORTG, 10);
        //     brightness = 8; // Medium brightness
        // }
    };

    /** Initialize the MAX7219 driver
     *  \param config Configuration settings
     */
    void Init(const Config& config);

    /** Set display brightness
     *  \param brightness Brightness level (0-15, where 0 is min, 15 is max)
     */
    void SetBrightness(uint8_t brightness);

    /** Clear the entire display */
    void Clear();

    /** Display a decimal number (0-9999)
     *  \param number Number to display
     *  \param leading_zeros If true, display leading zeros
     */
    void DisplayNumber(uint16_t number, bool leading_zeros = false);

    /** Display a number with decimal point
     *  \param number Number to display (integer part)
     *  \param decimal_position Position of decimal point (0-3, right to left)
     */
    void DisplayDecimal(uint16_t number, uint8_t decimal_position);

    /** Set a single digit
     *  \param digit Digit position (0-3, where 0 is rightmost)
     *  \param value Value to display (0-9, or 0x0F for blank)
     *  \param decimal_point Show decimal point after this digit
     */
    void SetDigit(uint8_t digit, uint8_t value, bool decimal_point = false);

    /** Set raw segment data for a digit
     *  \param digit Digit position (0-3)
     *  \param segments 8-bit segment pattern (bit 7=DP, bits 6-0=G-A)
     */
    void SetRaw(uint8_t digit, uint8_t segments);

    /** Display test mode - all LEDs on
     *  \param enable True to enable test mode, false to disable
     */
    void SetTestMode(bool enable);

    /** Enable or disable the display
     *  \param enable True to turn on display, false to turn off
     */
    void SetPower(bool enable);

  private:
    // MAX7219 Register addresses
    enum Register : uint8_t
    {
        REG_NOOP        = 0x00,
        REG_DIGIT0      = 0x01,
        REG_DIGIT1      = 0x02,
        REG_DIGIT2      = 0x03,
        REG_DIGIT3      = 0x04,
        REG_DIGIT4      = 0x05,
        REG_DIGIT5      = 0x06,
        REG_DIGIT6      = 0x07,
        REG_DIGIT7      = 0x08,
        REG_DECODE_MODE = 0x09,
        REG_INTENSITY   = 0x0A,
        REG_SCAN_LIMIT  = 0x0B,
        REG_SHUTDOWN    = 0x0C,
        REG_DISPLAY_TEST = 0x0F
    };

    // 7-segment digit patterns (for non-decode mode)
    static const uint8_t DIGIT_PATTERNS[10];

    SpiHandle spi_;
    GPIO cs_pin;
    uint8_t   brightness_;
    uint8_t   num_digits_;

    /** Write a command to a register
     *  \param reg Register address
     *  \param data Data byte to write
     */
    void WriteRegister(uint8_t reg, uint8_t data);
};

} // namespace daisy

#endif // MAX7219_H
