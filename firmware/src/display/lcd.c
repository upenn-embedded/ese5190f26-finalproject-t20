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

// Draw a 64x80 sprite scaled to 128x160
static void draw_screen(const uint8_t *pixels,
                        const uint16_t *palette)
{
    uint16_t colors[16];

    // Load the color palette from flash
    for (uint8_t i = 0; i < 16; i++) {
        colors[i] = pgm_read_word(&palette[i]);
    }

    // Column address range
    command(0x2A,
        (const uint8_t[]){
            0, LCD_X_OFFSET,
            0, 127 + LCD_X_OFFSET
        }, 4);

    // Row address range
    command(0x2B,
        (const uint8_t[]){
            0, LCD_Y_OFFSET,
            0, 159 + LCD_Y_OFFSET
        }, 4);

    PORTA.OUTCLR = LCD_CS;

    // Start writing display memory
    PORTC.OUTCLR = LCD_DC;
    spi_write(0x2C);
    PORTC.OUTSET = LCD_DC;

    for (uint8_t y = 0; y < 80; y++) {

        // Repeat each row twice
        for (uint8_t repeat = 0;
             repeat < 2;
             repeat++) {

            for (uint8_t x = 0; x < 32; x++) {

                uint8_t pair = pgm_read_byte(
                    pixels + (uint16_t)y * 32 + x
                );

                uint16_t a = colors[pair >> 4];
                uint16_t b = colors[pair & 0x0F];

                // First pixel, repeated twice
                spi_write(a >> 8);
                spi_write((uint8_t)a);

                spi_write(a >> 8);
                spi_write((uint8_t)a);

                // Second pixel, repeated twice
                spi_write(b >> 8);
                spi_write((uint8_t)b);

                spi_write(b >> 8);
                spi_write((uint8_t)b);
            }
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
            // Bubbles
            draw_screen(
                waiting_pixels,
                waiting_palette
            );
            break;

        case SEEKING:
            // Blossom
            draw_screen(
                seeking_pixels,
                seeking_palette
            );
            break;

        case PUSHING:
            // Buttercup
            draw_screen(
                pushing_pixels,
                pushing_palette
            );
            break;

        default:
            return;
    }

    shown = (uint8_t)state;
}