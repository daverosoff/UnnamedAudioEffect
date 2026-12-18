#include "max7219.h"
// #include "libdaisy.h"

namespace daisy
{

// 7-segment patterns for digits 0-9 (for reference, though we use decode mode)
// Format: DP G F E D C B A
const uint8_t Max7219::DIGIT_PATTERNS[10] = {
    0b01111110, // 0
    0b00110000, // 1
    0b01101101, // 2
    0b01111001, // 3
    0b00110011, // 4
    0b01011011, // 5
    0b01011111, // 6
    0b01110000, // 7
    0b01111111, // 8
    0b01111011  // 9
};

void Max7219::Init(const Config& config)
{
    brightness_ = config.brightness;

    // Configure CS pin as output
    // cs_ = config.cs_pin;
    // cs_.mode = GPIO_MODE_OUTPUT_PP;
    // cs_.pull = GPIO_NOPULL;
    // dsy_gpio_init(&cs_);
    // dsy_gpio_write(&cs_, 1); // CS high (inactive)

    GPIO::Config cs_config;
    cs_config.pin = config.cs_pin;
    cs_config.mode = GPIO::Mode::OUTPUT;
    cs_config.pull = GPIO::Pull::NOPULL;
    
    cs_pin.Init(config.cs_pin, cs_config);
    cs_pin.Write(true);

    // Configure SPI
    SpiHandle::Config spi_conf;
    spi_conf.periph         = config.periph;
    spi_conf.mode           = SpiHandle::Config::Mode::MASTER;
    spi_conf.direction      = SpiHandle::Config::Direction::TWO_LINES;
    spi_conf.datasize       = 8;
    spi_conf.clock_polarity = SpiHandle::Config::ClockPolarity::LOW;
    spi_conf.clock_phase    = SpiHandle::Config::ClockPhase::ONE_EDGE;
    spi_conf.nss            = SpiHandle::Config::NSS::SOFT;
    spi_conf.baud_prescaler = SpiHandle::Config::BaudPrescaler::PS_32;

    // Use default pins for the selected peripheral
    if(config.periph == SpiHandle::Config::Peripheral::SPI_1)
    {
        spi_conf.pin_config.sclk = {PORTG, 11};
        spi_conf.pin_config.miso = {PORTB, 4};
        spi_conf.pin_config.mosi = {PORTB, 5};
    }
    else if(config.periph == SpiHandle::Config::Peripheral::SPI_2)
    {
        spi_conf.pin_config.sclk = {PORTD, 3};
        spi_conf.pin_config.miso = {PORTC, 2};
        spi_conf.pin_config.mosi = {PORTC, 3};
    }

    spi_.Init(spi_conf);

    // Small delay for MAX7219 power-up
    System::Delay(50);

    // Initialize MAX7219
    WriteRegister(REG_DISPLAY_TEST, 0x00); // Normal operation (not test mode)
    WriteRegister(REG_DECODE_MODE, 0x0F);  // BCD decode for digits 0-3
    WriteRegister(REG_SCAN_LIMIT, 0x03);   // Scan digits 0-3 (4 digits)
    WriteRegister(REG_INTENSITY, brightness_); // Set brightness
    WriteRegister(REG_SHUTDOWN, 0x01);     // Normal operation (not shutdown)

    Clear();
}

void Max7219::WriteRegister(uint8_t reg, uint8_t data)
{
    uint8_t tx_buffer[2] = {reg, data};

    cs_pin.Write(0); // CS low (active)
    spi_.BlockingTransmit(tx_buffer, 2);
    cs_pin.Write(1); // CS high (inactive)
}

void Max7219::SetBrightness(uint8_t brightness)
{
    // Clamp to valid range (0-15)
    if(brightness > 15)
        brightness = 15;

    brightness_ = brightness;
    WriteRegister(REG_INTENSITY, brightness_);
}

void Max7219::Clear()
{
    // Blank all digits (0x0F = blank in BCD decode mode)
    for(uint8_t i = 0; i < 4; i++)
    {
        WriteRegister(REG_DIGIT0 + i, 0x0F);
    }
}

void Max7219::DisplayNumber(uint16_t number, bool leading_zeros)
{
    // Clamp to 4 digits
    if(number > 9999)
        number = 9999;

    uint8_t digits[4];
    digits[0] = number % 10;          // Ones
    digits[1] = (number / 10) % 10;   // Tens
    digits[2] = (number / 100) % 10;  // Hundreds
    digits[3] = (number / 1000) % 10; // Thousands

    bool found_nonzero = false;

    // Display from left to right (digit 3 to 0)
    for(int8_t i = 3; i >= 0; i--)
    {
        if(digits[i] != 0)
            found_nonzero = true;

        if(found_nonzero || leading_zeros || i == 0)
        {
            // Display the digit
            WriteRegister(REG_DIGIT0 + i, digits[i]);
        }
        else
        {
            // Blank leading zeros
            WriteRegister(REG_DIGIT0 + i, 0x0F);
        }
    }
}

void Max7219::DisplayDecimal(uint16_t number, uint8_t decimal_position)
{
    // Clamp to 4 digits
    if(number > 9999)
        number = 9999;

    // Clamp decimal position
    if(decimal_position > 3)
        decimal_position = 3;

    uint8_t digits[4];
    digits[0] = number % 10;          // Ones
    digits[1] = (number / 10) % 10;   // Tens
    digits[2] = (number / 100) % 10;  // Hundreds
    digits[3] = (number / 1000) % 10; // Thousands

    // Display all digits with decimal point at specified position
    for(uint8_t i = 0; i < 4; i++)
    {
        uint8_t digit_data = digits[i];

        // Add decimal point if this is the specified position
        if(i == decimal_position)
        {
            digit_data |= 0x80; // Set bit 7 for decimal point
        }

        WriteRegister(REG_DIGIT0 + i, digit_data);
    }
}

void Max7219::SetDigit(uint8_t digit, uint8_t value, bool decimal_point)
{
    if(digit > 3)
        return;

    if(value > 9 && value != 0x0F)
        value = 0x0F; // Blank if invalid

    uint8_t digit_data = value;

    if(decimal_point)
    {
        digit_data |= 0x80; // Set bit 7 for decimal point
    }

    WriteRegister(REG_DIGIT0 + digit, digit_data);
}

void Max7219::SetRaw(uint8_t digit, uint8_t segments)
{
    if(digit > 3)
        return;

    WriteRegister(REG_DIGIT0 + digit, segments);
}

void Max7219::SetTestMode(bool enable)
{
    WriteRegister(REG_DISPLAY_TEST, enable ? 0x01 : 0x00);
}

void Max7219::SetPower(bool enable)
{
    WriteRegister(REG_SHUTDOWN, enable ? 0x01 : 0x00);
}

} // namespace daisy
