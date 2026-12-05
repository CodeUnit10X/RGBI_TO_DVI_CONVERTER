#include "modetest.h"
#include <stdio.h>
#include <string.h>
#include <conio.h>
#include <i86.h>


//
// Raw (INT 10h + direct display memory) support for the PCjr/Tandy modes
// the Watcom graph library has no driver for: 8, 9 and 0Ah, plus the Tandy
// 1000 SL/TL/RL 640x200x16 mode (called mode 0Eh here, which is not a BIOS mode).
//
// Each display memory layout lives in its own small function below so a
// wrong layout is a one-function fix.
//

struct RawModeInfo {
    short       mode;
    short       xpix;
    short       ypix;
    short       colors;
    short       bpp;
    short       cols;           //text columns
    short       rows;           //text rows
    unsigned    vram_size;      //bytes of display memory to clear
    unsigned    segment;        //segment of the display memory
};

//key used for the Tandy 1000 SL/TL/RL 640x200x16 mode in the table below.  The
//BIOS has no such mode, it is entered by programming the video hardware.
static const short RAW_MODE_TGA2 = 0x0E;

static const RawModeInfo raw_modes[] = {
    { 0x08, 160, 200, 16, 4, 20, 25, 0x4000u, 0xB800u },
    { 0x09, 320, 200, 16, 4, 40, 25, 0x8000u, 0xB800u },
    { 0x0A, 640, 200,  4, 2, 80, 25, 0x8000u, 0xB800u },
    { 0x0E, 640, 200, 16, 4, 80, 25, 0xFA00u, 0xA000u }
};

static const int NUM_RAW_MODES = sizeof(raw_modes) / sizeof(raw_modes[0]);

static const RawModeInfo* find_raw_mode(short bios_mode) {
    for(int i = 0; i < NUM_RAW_MODES; i++) {
        if(raw_modes[i].mode == bios_mode) {
            return &raw_modes[i];
        }
    }
    return NULL;
}

static unsigned char __far* video_mem(unsigned segment) {
    return (unsigned char __far*)MK_FP(segment, 0);
}

//! mode 9, 320x200x16.  4 banks of 8K interleaved by (y & 3), 160 bytes per
//! line, 2 pixels per byte with the even pixel in the high nibble.
//! VERIFIED against TANBOX.ASM SETPIXEL.
static unsigned offset_mode9(short x, short y) {
    return (unsigned)(y & 3) * 0x2000u + (unsigned)(y >> 2) * 160u + (unsigned)(x >> 1);
}

//! mode 8, 160x200x16.  Assumed to be laid out like the CGA 320x200x4 mode:
//! 2 banks of 8K interleaved by (y & 1), 80 bytes per line, 2 pixels per byte
//! with the even pixel in the high nibble.
//! UNVERIFIED - from memory of the PCjr documentation, not checked on hardware.
static unsigned offset_mode8(short x, short y) {
    return (unsigned)(y & 1) * 0x2000u + (unsigned)(y >> 1) * 80u + (unsigned)(x >> 1);
}

//! mode 0Ah, 640x200x4.  Assumed to use the same 4 interleaved banks as mode 9
//! with 160 bytes per line, but with each pixel's two colour bits kept in
//! adjacent bytes: for every group of 8 pixels, the first byte holds bit 0 of
//! the colour and the next byte holds bit 1, bit 7 being the leftmost pixel.
//! This returns the offset of the first byte of the pair.
//! UNVERIFIED - from memory of the PCjr documentation, not checked on hardware.
static unsigned offset_modeA(short x, short y) {
    return (unsigned)(y & 3) * 0x2000u + (unsigned)(y >> 2) * 160u + (unsigned)(x >> 3) * 2u;
}

//! Tandy 1000 SL/TL/RL 640x200x16 at A000:0000.  Linear, 320 bytes per line,
//! 2 pixels per byte with the even pixel in the high nibble.
//! VERIFIED against TANDOTS.ASM SETPIXEL.
static unsigned offset_modeE(short x, short y) {
    return (unsigned)y * 320u + (unsigned)(x >> 1);
}

static void put_nibble(unsigned char __far* p, short x, unsigned char colour) {
    if(x & 1) {
        *p = (unsigned char)((*p & 0xF0) | (colour & 0x0F));
    } else {
        *p = (unsigned char)((*p & 0x0F) | ((colour & 0x0F) << 4));
    }
}

static void put_modeA(unsigned char __far* p, short x, unsigned char colour) {
    unsigned char mask = (unsigned char)(0x80 >> (x & 7));

    if(colour & 1) {
        p[0] |= mask;
    } else {
        p[0] &= (unsigned char)~mask;
    }
    if(colour & 2) {
        p[1] |= mask;
    } else {
        p[1] &= (unsigned char)~mask;
    }
}


//
// Tandy 1000 SL/TL/RL 640x200x16.  There is no BIOS mode for it, the video
// registers are programmed directly.  All values below are taken from
// TANDOTS.ASM (SET_SLTL_MODE / UNSET_SLTL_MODE).
//
struct RegPair {
    unsigned char index;
    unsigned char value;
};

static const RegPair tga2_crtc[] = {
    {0x10, 0x18}, {0x00, 0x71}, {0x01, 0x50}, {0x02, 0x5A}, {0x03, 0x0E},
    {0x04, 0xFF}, {0x05, 0x06}, {0x06, 0xC8}, {0x07, 0xE2}, {0x09, 0x00},
    {0x0C, 0x00}, {0x0D, 0x00}, {0x11, 0x00}, {0x12, 0x46}
};
static const RegPair tga2_array[] = {
    {0x01, 0x0F}, {0x02, 0x00}, {0x03, 0x10}, {0x05, 0x01}, {0x08, 0x02}
};

//the registers that put the hardware back into 80x25 colour text
static const RegPair text_crtc[] = {
    {0x00, 0x71}, {0x01, 0x50}, {0x02, 0x5A}, {0x03, 0xFE}, {0x04, 0x1C},
    {0x05, 0x01}, {0x06, 0x19}, {0x07, 0x1A}, {0x09, 0x08}, {0x0A, 0x06},
    {0x0B, 0x07}, {0x0C, 0x00}, {0x0D, 0x00}, {0x0E, 0x00}, {0x0F, 0x00},
    {0x10, 0x18}, {0x11, 0x20}, {0x12, 0x07}, {0x13, 0x00}
};
static const RegPair text_array[] = {
    {0x01, 0x0F}, {0x02, 0x00}, {0x03, 0x10}, {0x05, 0x00}, {0x08, 0x00}
};

static bool g_tga2_active = false;

//! 8 byte glyph of a character from the BIOS ROM font, or NULL if unavailable.
//! Characters 0-127 are at F000:FA6E (the IBM compatible location), 128-255 are
//! found through the INT 1Fh vector, which is only set when a program or
//! GRAFTABL has installed them.
//! UNVERIFIED on a Tandy - the F000:FA6E location is the PC compatible one.
static const unsigned char __far* rom_glyph(unsigned ch) {
    if(ch < 128u) {
        return (const unsigned char __far*)MK_FP(0xF000, 0xFA6E) + ch * 8u;
    }

    unsigned long vec = *(unsigned long __far*)MK_FP(0, 0x1F * 4);
    if(vec == 0) {
        return NULL;
    }
    return (const unsigned char __far*)MK_FP((unsigned)(vec >> 16), (unsigned)(vec & 0xFFFFu)) + (ch - 128u) * 8u;
}

//! write a table of index/data pairs, index port first then the data port
static void write_regs(unsigned index_port, unsigned data_port, const RegPair* regs, int count) {
    for(int i = 0; i < count; i++) {
        outp(index_port, regs[i].index);
        outp(data_port, regs[i].value);
    }
}

//! true on a Tandy 1000 SL/TL/RL (same test as VID_DETECT in TANDOTS.ASM).
//! Nothing is written to any port unless this passes.
static bool tga2_detect() {
    unsigned char __far* model = (unsigned char __far*)MK_FP(0xFFFF, 0x000E);
    unsigned char __far* sig   = (unsigned char __far*)MK_FP(0xFC00, 0x0000);

    if(*model != 0xFF || *sig != 0x21) {
        return false;               //not a Tandy 1000
    }

    union REGS r;
    r.h.ah = 0xC0;                  //get system configuration
    int86(0x15, &r, &r);
    return r.x.cflag == 0;          //carry set: original Tandy 1000 / PCjr
}

static void tga2_enter() {
    union REGS r;
    r.x.ax = 0x0003;                //text mode first so the BIOS data is valid
    int86(0x10, &r, &r);

    outp(0x3D8, 0x13);              //video off while the registers are loaded
    write_regs(0x3D4, 0x3D5, tga2_crtc, sizeof(tga2_crtc) / sizeof(tga2_crtc[0]));
    write_regs(0x3DA, 0x3DE, tga2_array, sizeof(tga2_array) / sizeof(tga2_array[0]));
    outp(0x3D9, 0x00);              //border colour
    outp(0x3DD, 0x00);              //extended RAM paging off
    outp(0x3DF, 0x24);              //addressing mode / page select

    _fmemset(video_mem(0xA000u), 0, 0xFA00u);

    outp(0x3D8, 0x1B);              //video on
    g_tga2_active = true;
}

//! put the hardware back to 80x25 text.  The caller sets a BIOS mode after this.
static void tga2_leave() {
    outp(0x3D8, 0x01);
    write_regs(0x3D4, 0x3D5, text_crtc, sizeof(text_crtc) / sizeof(text_crtc[0]));
    outp(0x3D9, 0x00);
    outp(0x3DD, 0x00);
    write_regs(0x3DA, 0x3DE, text_array, sizeof(text_array) / sizeof(text_array[0]));
    outp(0x3DF, 0x3F);

    //blank the text screen, white on black
    unsigned short __far* text = (unsigned short __far*)video_mem(0xB800u);
    for(unsigned i = 0; i < 0x2000u; i++) {
        text[i] = 0x0720;
    }

    outp(0x3D8, 0x29);
    g_tga2_active = false;
}

//
// A tiny 5x7 font in an 8x8 cell, only the characters mode_info prints.
// The BIOS teletype call writes to the text screen in this mode, so the
// text has to be drawn by hand.  Unknown characters are drawn blank.
//
struct Glyph {
    char          ch;
    unsigned char rows[8];          //bit 7 is the leftmost pixel
};

static const Glyph glyphs[] = {
    {'0', {0x70,0x88,0x98,0xA8,0xC8,0x88,0x70,0x00}},
    {'1', {0x20,0x60,0x20,0x20,0x20,0x20,0x70,0x00}},
    {'2', {0x70,0x88,0x08,0x10,0x20,0x40,0xF8,0x00}},
    {'3', {0xF0,0x08,0x08,0x70,0x08,0x08,0xF0,0x00}},
    {'4', {0x10,0x30,0x50,0x90,0xF8,0x10,0x10,0x00}},
    {'5', {0xF8,0x80,0xF0,0x08,0x08,0x88,0x70,0x00}},
    {'6', {0x30,0x40,0x80,0xF0,0x88,0x88,0x70,0x00}},
    {'7', {0xF8,0x08,0x10,0x20,0x40,0x40,0x40,0x00}},
    {'8', {0x70,0x88,0x88,0x70,0x88,0x88,0x70,0x00}},
    {'9', {0x70,0x88,0x88,0x78,0x08,0x10,0x60,0x00}},
    {'m', {0x00,0x00,0xD0,0xA8,0xA8,0xA8,0xA8,0x00}},
    {'o', {0x00,0x00,0x70,0x88,0x88,0x88,0x70,0x00}},
    {'d', {0x08,0x08,0x68,0x98,0x88,0x98,0x68,0x00}},
    {'e', {0x00,0x00,0x70,0x88,0xF8,0x80,0x70,0x00}},
    {'c', {0x00,0x00,0x70,0x80,0x80,0x80,0x70,0x00}},
    {'l', {0x60,0x20,0x20,0x20,0x20,0x20,0x70,0x00}},
    {'r', {0x00,0x00,0xB0,0xC8,0x80,0x80,0x80,0x00}},
    {'s', {0x00,0x00,0x78,0x80,0x70,0x08,0xF0,0x00}},
    {'x', {0x00,0x00,0x88,0x50,0x20,0x50,0x88,0x00}},
    {'p', {0x00,0x00,0xF0,0x88,0x88,0xF0,0x80,0x80}},
    {'i', {0x20,0x00,0x60,0x20,0x20,0x20,0x70,0x00}},
    {'y', {0x00,0x00,0x88,0x88,0x88,0x78,0x08,0x70}}
};
static const int NUM_GLYPHS = sizeof(glyphs) / sizeof(glyphs[0]);

static const Glyph* find_glyph(char ch) {
    for(int i = 0; i < NUM_GLYPHS; i++) {
        if(glyphs[i].ch == ch) {
            return &glyphs[i];
        }
    }
    return NULL;
}

static void bios_putc(char ch, unsigned char colour) {
    union REGS r;
    r.h.ah = 0x0E;         //teletype output
    r.h.al = ch;
    r.h.bh = 0;            //page
    r.h.bl = colour;       //foreground colour in graphics modes
    int86(0x10, &r, &r);
}


//! ask the graph library for a mode.  It returns 0 when the hardware cannot
//! do the mode.
static bool set_lib_mode(short lib_mode) {
    return _setvideomode(lib_mode) != 0;
}

//! true for every mode set_mode() knows how to set
static bool is_known_mode(Modes mode) {
    switch(mode) {
        case TEXT_40_25_8_8_BW:
        case TEXT_40_25_8_8_16:
        case TEXT_80_25_8_8_BW:
        case TEXT_80_25_8_8_16:
        case TEXT_80_25_9_14_MONO:
        case GRFX_320_200_4:
        case GRFX_320_200_BW:
        case GRFX_640_200_2:
        case GRFX_160_200_16:
        case GRFX_320_200_16:
        case GRFX_640_200_4:
        case GRFX_EGA_320_200_16:
        case GRFX_EGA_640_200_16:
        case GRFX_EGA_640_350_2:
        case GRFX_EGA_640_350_16:
        case GRFX_MAX_RESOLUTION:
        case GRFX_MAX_COLORS:
        case GRFX_TGA_640_200_16:
            return true;
        default:
            return false;
    }
}

ModeTest::ModeTest() {
    graphics_mode = false;
    raw_mode_ = false;
    next_pattern = 0;    //what -1 (the next one) shows
    last_pattern = 0;    //what is on the screen now

    //get the default mode
    _getvideoconfig(&vc_);
}

ModeTest::~ModeTest() {
    if(g_tga2_active) {
        tga2_leave();
    }
    if(vc_.mode != _DEFAULTMODE) {
        _setvideomode(_DEFAULTMODE);
    }
}


//patterns: 0 = mode info, 1 = character set, 2 = colour bars, 3 = box
bool ModeTest::update_pattern(int pattern) {
    if(pattern == -1) {
        pattern = next_pattern;
    }
    if(pattern < 0 || pattern >= NUM_PATTERNS) {
        return false;               //leave the cycle where it was
    }
    //an explicit pattern moves the cycle on from there as well
    next_pattern = (pattern + 1) % NUM_PATTERNS;
    last_pattern = pattern;

    if(pattern == 0) {
        mode_info();
    } else if(pattern == 1) {
        generate_text();
    } else if(pattern == 2) {
        generate_colorbars();
    } else {
        generate_box();
    }

    return true;
}


Modes ModeTest::get_next_mode() {

    static const Modes mode_list[] = {  TEXT_40_25_8_8_BW,
        TEXT_40_25_8_8_16,
        TEXT_80_25_8_8_BW,
        TEXT_80_25_8_8_16,
        TEXT_80_25_9_14_MONO,
        GRFX_320_200_4,
        GRFX_320_200_BW,
        GRFX_640_200_2,
        GRFX_160_200_16,
        GRFX_320_200_16,
        GRFX_640_200_4,
        GRFX_EGA_320_200_16,
        GRFX_EGA_640_200_16,
        GRFX_EGA_640_350_2,
        GRFX_EGA_640_350_16,
        GRFX_MAX_RESOLUTION,
        GRFX_MAX_COLORS,
        GRFX_TGA_640_200_16
    };

    static short current_mode = 0;

    current_mode = current_mode % NUM_MODES;
    return mode_list[current_mode++];
}

bool ModeTest::set_mode(Modes mode) {
    //reject an unknown mode before anything is changed
    if(!is_known_mode(mode)) {
        return false;
    }

    //the 640x200x16 Tandy mode has to be undone by hand before the BIOS
    //(or the library) can be asked for another mode
    if(g_tga2_active) {
        tga2_leave();
    }
    raw_mode_ = false;

    bool ok = true;

    switch(mode) {
        case TEXT_40_25_8_8_BW:
        {
            graphics_mode = false;
            ok = set_lib_mode(_TEXTBW40);
            break;
        }
        case TEXT_40_25_8_8_16:
        {
            graphics_mode = false;
            ok = set_lib_mode(_TEXTC40);
            break;
        }
        case TEXT_80_25_8_8_BW:
        {
            graphics_mode = false;
            ok = set_lib_mode(_TEXTBW80);
            break;
        }
        case TEXT_80_25_8_8_16:
        {
            graphics_mode = false;
            ok = set_lib_mode(_TEXTC80);
            break;
        }
        case TEXT_80_25_9_14_MONO:
        {
            graphics_mode = false;
            ok = set_lib_mode(_TEXTMONO);
            break;
        }
        case GRFX_320_200_4:
        {
            graphics_mode = true;
            ok = set_lib_mode(_MRES4COLOR);
            break;
        }
        case GRFX_320_200_BW:
        {
            graphics_mode = true;
            ok = set_lib_mode(_MRESNOCOLOR);
            break;
        }
        case GRFX_640_200_2:
        {
            graphics_mode = true;
            ok = set_lib_mode(_HRESBW);
            break;
        }
        case GRFX_160_200_16:
        {
            //PCjr/Tandy only, not supported by the graph library
            ok = raw_set_mode(0x08);
            break;
        }
        case GRFX_320_200_16:
        {
            //PCjr/Tandy only, not supported by the graph library
            ok = raw_set_mode(0x09);
            break;
        }
        case GRFX_640_200_4:
        {
            //PCjr/Tandy only, not supported by the graph library
            ok = raw_set_mode(0x0A);
            break;
        }
        case GRFX_EGA_320_200_16:
        {
            graphics_mode = true;
            ok = set_lib_mode(_MRES16COLOR);
            break;
        }
        case GRFX_EGA_640_200_16:
        {
            graphics_mode = true;
            ok = set_lib_mode(_HRES16COLOR);
            break;
        }
        case GRFX_EGA_640_350_2:
        {
            graphics_mode = true;
            ok = set_lib_mode(_ERESNOCOLOR);
            //350-line modes use an 8x14 cell, which trips a font offset bug
            //in the library's graphics _outtext; 43 rows selects the 8x8 font
            if(ok) {
                _settextrows(43);
            }
            break;
        }
        case GRFX_EGA_640_350_16:
        {
            graphics_mode = true;
            ok = set_lib_mode(_ERESCOLOR);
            if(ok) {
                _settextrows(43);   //see note above
            }
            break;
        }
        case GRFX_MAX_RESOLUTION:
        {
            graphics_mode = true;
            ok = set_lib_mode(_MAXRESMODE);
            break;
        }
        case GRFX_MAX_COLORS:
        {
            graphics_mode = true;
            ok = set_lib_mode(_MAXCOLORMODE);
            break;
        }
        case GRFX_TGA_640_200_16:
        {
            //Tandy 1000 SL/TL/RL only, not a BIOS mode
            ok = raw_set_mode(RAW_MODE_TGA2);
            break;
        }
        default:
            ok = false;     //not reached, is_known_mode() filtered it
            break;
    };

    //a raw mode set is invisible to the library, so raw_set_mode() has
    //already filled in vc_ by hand
    if(!raw_mode_) {
        _getvideoconfig(&vc_);

        //the library's palette init sets the EGA overscan (border) register
        //to 0x10 (secondary green), which tints the border on real hardware.
        //This must come after _settextrows(), which redoes the BIOS mode set
        if(vc_.adapter == _EGA) {
            union REGS r;
            r.x.ax = 0x1001;    //set overscan (border) colour
            r.h.bh = 0x00;      //black
            int86(0x10, &r, &r);
        }
    }

    return ok;
}

const char* ModeTest::get_adapter() {
    switch(vc_.adapter) {
        case _NODISPLAY: return "NO DISPLAY ADAPTER DETECTED";
        case _UNKNOWN:   return "Unknown DISPLAY ADAPTER DETECTED";
        case _MDPA:      return "Monochrome DISPLAY ADAPTER DETECTED";
        case _CGA:       return "CGA DISPLAY ADAPTER DETECTED";
        case _HERCULES:  return "Hercules DISPLAY ADAPTER DETECTED";
        case _MCGA:      return "Multi-Color DISPLAY ADAPTER DETECTED";
        case _EGA:       return "EGA DISPLAY ADAPTER DETECTED";
        default:         return "ERROR DISPLAY ADAPTER UNKNOWN";
    }
}

const char*  ModeTest::get_monitor() {
    switch(vc_.monitor) {
        case _MONO:         return "MONO MONITOR DETECTED";
        case _COLOR:        return "COLOR MONITOR DETECTED";
        case _ENHANCED:     return "ENHANCED MONITOR DETECTED";
        case _ANALOGMONO:   return "ANALOGMONO MONITOR DETECTED";
        case _ANALOGCOLOR:  return "ANALOGCOLOR MONITOR DETECTED";
        default:            return "MONITOR UNKNOWN";
    }
}

void ModeTest::mode_info() {
    if(raw_mode_) {
        raw_mode_info();
        return;
    }

    char buff[255];
    sprintf(buff, "mode[%s]  = %d\nvideo pages = %d\nmemory      = %d\nnum colors  = %d\n%s= %d\n%s= %d",
            (graphics_mode) ? "grfx" : "text",
            vc_.mode,
            vc_.numvideopages,
            vc_.memory,
            vc_.numcolors,
            (graphics_mode) ? "xpixs       " : "cols        ",
            (graphics_mode) ? vc_.numxpixels : vc_.numtextcols,
            (graphics_mode) ? "ypixs       " : "rows        ",
            (graphics_mode) ? vc_.numypixels : vc_.numtextrows);

    _clearscreen(_GCLEARSCREEN);

    _outtext(&buff[0]);
}

//! show all 256 characters as a 16x16 grid starting at the top left
void ModeTest::generate_text() {
    if(!graphics_mode) {
        //text mode: put every character code straight into the display
        //memory so that control codes (7, 8, 10, 13...) show their glyphs too
        unsigned segment = (vc_.mode == _TEXTMONO) ? 0xB000u : 0xB800u;
        unsigned short __far* cells = (unsigned short __far*)video_mem(segment);

        _clearscreen(_GCLEARSCREEN);
        for(unsigned ch = 0; ch < 256u; ch++) {
            cells[(ch >> 4) * vc_.numtextcols + (ch & 15)] = (unsigned short)(0x0700u | ch);
        }
        return;
    }

    if(raw_mode_ && vc_.mode == RAW_MODE_TGA2) {
        //no BIOS text output in this mode, draw the ROM font ourselves,
        //2 pixels wide and 1 tall per font pixel like raw_print()
        raw_clear();
        for(unsigned ch = 0; ch < 256u; ch++) {
            const unsigned char __far* glyph = rom_glyph(ch);
            if(glyph == NULL) {
                continue;
            }
            for(short gy = 0; gy < 8; gy++) {
                for(short gx = 0; gx < 8; gx++) {
                    if(glyph[gy] & (0x80 >> gx)) {
                        short px = 8 + (short)(ch & 15) * 20 + gx * 2;
                        short py = 8 + (short)(ch >> 4) * 10 + gy;
                        raw_plot(px, py, (unsigned char)(vc_.numcolors - 1));
                        raw_plot(px + 1, py, (unsigned char)(vc_.numcolors - 1));
                    }
                }
            }
        }
        return;
    }

    //other graphics modes: the BIOS "write character" call draws any code
    //(the library's _outtext cannot print control codes or 0) without
    //moving the cursor, so place the cursor for every character
    if(raw_mode_) {
        raw_clear();
    } else {
        _clearscreen(_GCLEARSCREEN);
    }

    unsigned char colour = (unsigned char)((vc_.numcolors >= 16) ? 15 : (vc_.numcolors - 1));
    for(unsigned ch = 0; ch < 256u; ch++) {
        union REGS r;
        r.h.ah = 0x02;                  //cursor position
        r.h.bh = 0;
        r.h.dh = (unsigned char)(ch >> 4);
        r.h.dl = (unsigned char)(ch & 15);
        int86(0x10, &r, &r);

        r.h.ah = 0x09;                  //write character at the cursor
        r.h.al = (unsigned char)ch;
        r.h.bh = 0;
        r.h.bl = colour;
        r.x.cx = 1;
        int86(0x10, &r, &r);
    }
}

void ModeTest::generate_box() {
    //silently refuse if we're not in a grpahics mode
    if (!graphics_mode) return;

    if(raw_mode_) {
        raw_generate_box();
        return;
    }

    _clearscreen(_GCLEARSCREEN);

    short color = _getcolor();
    short x_center = vc_.numxpixels / 2;
    short y_center = vc_.numypixels / 2;
    _setcolor(vc_.numcolors-1);

    //draw a 1 pixel border
    _rectangle(_GBORDER, 0, 0, vc_.numxpixels-1, vc_.numypixels-1);

    //draw center cross hairs
    _moveto(x_center-10, y_center);
    _lineto(x_center+10, y_center);
    _moveto(x_center, y_center-10);
    _lineto(x_center, y_center+10);

    _setcolor(color);

}

void ModeTest::generate_colorbars() {
    //silently refuse if we're not in a grpahics mode
    if (!graphics_mode) return;

    if(raw_mode_) {
        raw_generate_colorbars();
        return;
    }

    int num_bars = vc_.numcolors;
    int bar_width = vc_.numxpixels / num_bars;

    _clearscreen(_GCLEARSCREEN);

    for(int i = 0; i < num_bars; i++) {
        _setcolor(i);
        _rectangle(_GFILLINTERIOR, (i*bar_width), 0, (i*bar_width)+bar_width, vc_.numypixels);
    }

}


void ModeTest::dump_video_cfg() {
    printf("mode = %d\npages = %d\nadapter = %d\nbpp = %d\nmemory = %d\nmonitor = %d\nnumcolors = %d\ntcols = %d\ntrows = %d\nxpix = %d\nypix = %d\n", vc_.mode, vc_.numvideopages, vc_.adapter, vc_.bitsperpixel, vc_.memory, vc_.monitor, vc_.numcolors, vc_.numtextcols, vc_.numtextrows, vc_.numxpixels, vc_.numypixels);
}


//
// raw mode support
//

bool ModeTest::raw_set_mode(short bios_mode) {
    const RawModeInfo* info = find_raw_mode(bios_mode);
    if(info == NULL) {
        return false;
    }

    bool ok;
    if(bios_mode == RAW_MODE_TGA2) {
        //no BIOS support, check we are on the right machine before touching
        //any ports.  Ask the library about the machine while it is still in
        //a mode it understands, then program the hardware.
        ok = tga2_detect();
        if(ok) {
            _getvideoconfig(&vc_);
            tga2_enter();
        }
    } else {
        union REGS r;
        r.h.ah = 0x00;                  //set video mode
        r.h.al = (unsigned char)bios_mode;
        int86(0x10, &r, &r);

        r.h.ah = 0x0F;                  //read it back
        int86(0x10, &r, &r);

        ok = ((r.h.al & 0x7F) == bios_mode);
        if(ok) {
            //start from what the library knows (adapter, monitor...)
            _getvideoconfig(&vc_);
        }
    }

    if(!ok) {
        //not a PCjr/Tandy (or not an SL/TL/RL), go back to where we started
        _setvideomode(_DEFAULTMODE);
        _getvideoconfig(&vc_);
        graphics_mode = false;
        raw_mode_ = false;
        return ok;
    }

    //overwrite the fields that describe the mode we set behind the library's back
    vc_.mode          = info->mode;
    vc_.numxpixels    = info->xpix;
    vc_.numypixels    = info->ypix;
    vc_.numcolors     = info->colors;
    vc_.bitsperpixel  = info->bpp;
    vc_.numtextcols   = info->cols;
    vc_.numtextrows   = info->rows;
    vc_.numvideopages = 1;

    graphics_mode = true;
    raw_mode_ = true;
    return ok;
}

void ModeTest::raw_plot(short x, short y, unsigned char colour) {
    if(x < 0 || y < 0 || x >= vc_.numxpixels || y >= vc_.numypixels) {
        return;
    }

    const RawModeInfo* info = find_raw_mode(vc_.mode);
    if(info == NULL) {
        return;
    }
    unsigned char __far* vram = video_mem(info->segment);

    switch(vc_.mode) {
        case 0x08:
            put_nibble(vram + offset_mode8(x, y), x, colour);
            break;
        case 0x09:
            put_nibble(vram + offset_mode9(x, y), x, colour);
            break;
        case 0x0A:
            put_modeA(vram + offset_modeA(x, y), x, colour);
            break;
        case 0x0E:
            put_nibble(vram + offset_modeE(x, y), x, colour);
            break;
        default:
            break;
    }
}

void ModeTest::raw_fill_rect(short x1, short y1, short x2, short y2, unsigned char colour) {
    short t;

    if(x1 > x2) { t = x1; x1 = x2; x2 = t; }
    if(y1 > y2) { t = y1; y1 = y2; y2 = t; }
    if(x1 < 0) x1 = 0;
    if(y1 < 0) y1 = 0;
    if(x2 >= vc_.numxpixels) x2 = vc_.numxpixels - 1;
    if(y2 >= vc_.numypixels) y2 = vc_.numypixels - 1;

    for(short y = y1; y <= y2; y++) {
        for(short x = x1; x <= x2; x++) {
            raw_plot(x, y, colour);
        }
    }
}

void ModeTest::raw_clear() {
    const RawModeInfo* info = find_raw_mode(vc_.mode);
    if(info == NULL) {
        return;
    }
    _fmemset(video_mem(info->segment), 0, info->vram_size);
}

void ModeTest::raw_print(const char* text) {
    unsigned char colour = (unsigned char)(vc_.numcolors - 1);

    if(vc_.mode == RAW_MODE_TGA2) {
        //the BIOS teletype would write to the text screen, draw the glyphs
        //ourselves: 2 pixels wide and 1 tall per font pixel, because the
        //pixels of this mode are taller than they are wide
        short col = 0;
        short row = 0;
        for(; *text != '\0'; ++text) {
            if(*text == '\n') {
                col = 0;
                row++;
                continue;
            }
            const Glyph* g = find_glyph(*text);
            if(g != NULL) {
                for(short gy = 0; gy < 8; gy++) {
                    for(short gx = 0; gx < 8; gx++) {
                        if(g->rows[gy] & (0x80 >> gx)) {
                            short px = 8 + col * 16 + gx * 2;
                            short py = 8 + row * 10 + gy;
                            raw_plot(px, py, colour);
                            raw_plot(px + 1, py, colour);
                        }
                    }
                }
            }
            col++;
        }
        return;
    }

    for(; *text != '\0'; ++text) {
        if(*text == '\n') {
            bios_putc('\r', colour);    //the BIOS does not add the CR
        }
        bios_putc(*text, colour);
    }
}

void ModeTest::raw_mode_info() {
    //kept short, mode 8 only has 20 text columns
    char buff[80];
    sprintf(buff, "mode %d\ncolors %d\nxpix %d\nypix %d\n",
            vc_.mode, vc_.numcolors, vc_.numxpixels, vc_.numypixels);

    raw_clear();

    union REGS r;
    r.h.ah = 0x02;                  //cursor to the top left
    r.h.bh = 0;
    r.h.dh = 0;
    r.h.dl = 0;
    int86(0x10, &r, &r);

    raw_print(buff);
}

void ModeTest::raw_generate_box() {
    raw_clear();

    //white-ish border and a red (or colour 2 on 4 colours) cross hairs
    unsigned char border_colour = (vc_.numcolors > 4) ? 7 : 3;
    unsigned char cross_colour  = (vc_.numcolors > 4) ? 4 : 2;
    short x_max = vc_.numxpixels - 1;
    short y_max = vc_.numypixels - 1;
    short x_center = vc_.numxpixels / 2;
    short y_center = vc_.numypixels / 2;

    //1 pixel border
    raw_fill_rect(0, 0, x_max, 0, border_colour);
    raw_fill_rect(0, y_max, x_max, y_max, border_colour);
    raw_fill_rect(0, 0, 0, y_max, border_colour);
    raw_fill_rect(x_max, 0, x_max, y_max, border_colour);

    //center cross hairs
    raw_fill_rect(x_center - 10, y_center, x_center + 10, y_center, cross_colour);
    raw_fill_rect(x_center, y_center - 10, x_center, y_center + 10, cross_colour);
}

void ModeTest::raw_generate_colorbars() {
    raw_clear();

    int num_bars = vc_.numcolors;
    int bar_width = vc_.numxpixels / num_bars;

    for(int i = 0; i < num_bars; i++) {
        raw_fill_rect(i * bar_width, 0, (i * bar_width) + bar_width - 1, vc_.numypixels - 1, (unsigned char)i);
    }
}
