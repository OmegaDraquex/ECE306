//==============================================================================
// File Name: menus.h
// Description: Header file for ECE 306 Homework 09 scrolling menu system:
//              - Splash screen (" Anthony  ", "Homework 9", " Bianchi  ")
//              - Main Menu (Resistors, Shapes, Song)
//              - Resistor Color Codes Menu (Table 1)
//              - Shapes 3-Line Big-Mid Menu (Table 2)
//              - Red and White Song Scrolling Menu (Table 3)
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+ / TI CGT MSP430 v21.6+
//==============================================================================

#ifndef MENUS_H_
#define MENUS_H_

#include "msp430.h"

//------------------------------------------------------------------------------
// Homework 09 Menu State Identifiers
//------------------------------------------------------------------------------
#define HW9_STATE_SPLASH            (0)
#define HW9_STATE_MAIN_MENU         (1)
#define HW9_STATE_RESISTORS         (2)
#define HW9_STATE_SHAPES            (3)
#define HW9_STATE_SONG              (4)

//------------------------------------------------------------------------------
// Homework 09 Main Menu Item Indices (3 Items)
//------------------------------------------------------------------------------
#define HW9_ITEM_RESISTORS          (0)
#define HW9_ITEM_SHAPES             (1)
#define HW9_ITEM_SONG               (2)
#define HW9_MAIN_MENU_COUNT         (3)

//------------------------------------------------------------------------------
// Thumbwheel 10-Bit ADC Thresholds (ADC_Thumb: 0..1023)
//------------------------------------------------------------------------------
// 3-Item Main Menu Divisions (0..340, 341..681, 682..1023)
#define HW9_ADC_MAIN_ITEM_0_MAX     (340)
#define HW9_ADC_MAIN_ITEM_1_MAX     (681)

// 10-Item Menu Step (Resistors & Shapes: 10 items across 0..1023)
#define HW9_MENU_10_COUNT           (10)
#define HW9_MENU_10_MAX_IDX         (9)
#define HW9_ADC_10_STEP             (102)

// Song Menu Scrolling Parameters (Counter-Clockwise Only, Multi-Twist)
// Divided into 32 comfortable buckets across the thumbwheel (1024 / 32 = 32 ADC counts per char)
// With hysteresis deadband to prevent ADC jitter from false-advancing characters.
#define HW9_SONG_BUCKET_SHIFT       (5)     // Right-shift 10-bit ADC by 5 -> 0..31 (32 buckets)
#define HW9_SONG_BUCKET_MAX         (31)
#define HW9_SONG_HYSTERESIS_ADC     (8)     // Minimum ADC delta to register intentional turn
#define HW9_SONG_WINDOW_LEN         (10)    // 10 visible characters on DOGS104 big middle line
#define HW9_SONG_ALT_MASK           (0x01)  // Bitmask to alternate Red&White / White&Red headers

//------------------------------------------------------------------------------
// Public State & Interface Prototypes
//------------------------------------------------------------------------------
extern unsigned char hw9_menu_state;
extern unsigned char hw9_selected_item;
extern unsigned int hw9_song_offset;
extern unsigned char lcd_is_big_mid;

void Init_Menus(void);
void Ensure_LCD_4Line(void);
void Ensure_LCD_Big_Mid(void);
void Main_Menu(void);
void Resistor_Menu(void);
void Shapes_Menu(void);
void Song_Menu(void);
void Menus_Process(void);
void Menus_Handle_SW1(void);
void Menus_Handle_SW2(void);
unsigned char Menus_Is_Locked(void);

#endif /* MENUS_H_ */
