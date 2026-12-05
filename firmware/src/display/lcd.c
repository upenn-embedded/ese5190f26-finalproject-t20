#include <processor/processor.h>
#include <avr/io.h>
#include <util/delay.h>
#include <avr/pgmspace.h>
#include <stdint.h>
#include "lcd.h"
#include "powerpuff_sprites.h"

// LCD pin definitions
#define LCD_CS  PIN7_bm  // PA7
#define LCD_DC  PIN5_bm  // PC5
#define LCD_RST PIN4_bm  // PC4

#define LCD_X_OFFSET 0
#define LCD_Y_OFFSET 0
#define LCD_MADCTL 0xC0

static uint8_t shown = 0xFF;

// Send one byte over SPI
static void spi_write(uint8_t data)
{
    SPI0.DATA = data;

    while (!(SPI0.INTFLAGS & SPI_IF_bm)) {
    }

    (void)SPI0.DATA;
}

// Send LCD command and associated data
static void command(uint8_t cmd,
                    const uint8_t *data,
                    uint8_t n)
{
    PORTA.OUTCLR = LCD_CS;

    // Command mode
    PORTC.OUTCLR = LCD_DC;
    spi_write(cmd);

    // Data mode
    PORTC.OUTSET = LCD_DC;

    while (n--) {
        spi_write(*data++);
    }

    PORTA.OUTSET = LCD_CS;
}

// Initialize LCD and hardware SPI
void lcd_init(void)
{
    // PA4: MOSI
    // PA6: SCK
    // PA7: CS

    PORTA.OUTSET = LCD_CS;
    PORTA.OUTCLR = PIN4_bm | PIN6_bm;

    PORTA.DIRSET = PIN4_bm |
                   PIN6_bm |
                   LCD_CS;

    // PC5: Data/Command
    // PC4: Reset

    PORTC.OUTSET = LCD_DC | LCD_RST;
    PORTC.DIRSET = LCD_DC | LCD_RST;

    // Default SPI0 pin routing
    PORTMUX.SPIROUTEA &=
        (uint8_t)~PORTMUX_SPI0_gm;

    // SPI master, mode 0
    SPI0.CTRLB = SPI_SSD_bm;

    SPI0.CTRLA = SPI_ENABLE_bm |
                 SPI_MASTER_bm |
                 SPI_CLK2X_bm;

    // Hardware reset
    PORTC.OUTCLR = LCD_RST;
    _delay_ms(20);

    PORTC.OUTSET = LCD_RST;
    _delay_ms(150);

    // Software reset
    command(0x01, 0, 0);
    _delay_ms(150);

    // Exit sleep mode
    command(0x11, 0, 0);
    _delay_ms(150);

    // Frame rate configuration
    command(0xB1,
        (const uint8_t[]){0x01, 0x2C, 0x2D}, 3);

    command(0xB2,
        (const uint8_t[]){0x01, 0x2C, 0x2D}, 3);

    command(0xB3,
        (const uint8_t[]){
            0x01, 0x2C, 0x2D,
            0x01, 0x2C, 0x2D
        }, 6);

    // Display inversion configuration
    command(0xB4,
        (const uint8_t[]){0x07}, 1);

    // Power configuration
    command(0xC0,
        (const uint8_t[]){0xA2, 0x02, 0x84}, 3);

    command(0xC1,
        (const uint8_t[]){0xC5}, 1);

    command(0xC2,
        (const uint8_t[]){0x0A, 0x00}, 2);

    command(0xC3,
        (const uint8_t[]){0x8A, 0x2A}, 2);

    command(0xC4,
        (const uint8_t[]){0x8A, 0xEE}, 2);

    command(0xC5,
        (const uint8_t[]){0x0E}, 1);

    // Disable display inversion
    command(0x20, 0, 0);

    // Display orientation
    command(0x36,
        (const uint8_t[]){LCD_MADCTL}, 1);

    // RGB565: 16 bits per pixel
    command(0x3A,
        (const uint8_t[]){0x05}, 1);

    // Normal display mode
    command(0x13, 0, 0);
    _delay_ms(10);

    // Turn display on
    command(0x29, 0, 0);
    _delay_ms(100);

    shown = 0xFF;
}

static void begin_screen_write(void)
{
    command(0x2A,
        (const uint8_t[]){
            0, LCD_X_OFFSET,
            0, 127 + LCD_X_OFFSET
        }, 4);

    command(0x2B,
        (const uint8_t[]){
            0, LCD_Y_OFFSET,
            0, 159 + LCD_Y_OFFSET
        }, 4);

    PORTA.OUTCLR = LCD_CS;
    PORTC.OUTCLR = LCD_DC;
    spi_write(0x2C);
    PORTC.OUTSET = LCD_DC;
}

// Draw a lossless RGB565 image from flash.
static void draw_rle_screen(uint32_t address, uint16_t run_count)
{
    begin_screen_write();

    for (uint16_t run = 0; run < run_count; run++) {
        uint8_t count = pgm_read_byte_far(address++);
        uint8_t high = pgm_read_byte_far(address++);
        uint8_t low = pgm_read_byte_far(address++);
        for (uint8_t pixel = 0; pixel < count; pixel++) {
            spi_write(high);
            spi_write(low);
        }
    }

    PORTA.OUTSET = LCD_CS;
}

// Display the character corresponding to robot state
void lcd_show_state(RobotOp state)
{
    // Avoid unnecessary screen redraws
    if ((uint8_t)state == shown) {
        return;
    }

    switch (state) {
        case WAITING:
            draw_rle_screen(
                pgm_get_far_address(waiting_rgb565_rle), WAITING_RLE_RUNS);
            break;

        case SEEKING:
            draw_rle_screen(
                pgm_get_far_address(seeking_rgb565_rle), SEEKING_RLE_RUNS);
            break;

        case PUSHING:
            draw_rle_screen(
                pgm_get_far_address(pushing_rgb565_rle), PUSHING_RLE_RUNS);
            break;

        default:
            return;
    }

    shown = (uint8_t)state;
}