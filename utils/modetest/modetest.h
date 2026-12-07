#if !defined(_MODE_TEST_H_)
#define _MODE_TEST_H_

#include <graph.h>


//! modes corresponding to video modes, either text or graphics.
//! text mode format is row x cols x gly h x gly w x colors
//! graphics mode format is x pixels x y pixels x colors
//! ega, tandy unique modes are labeled as such
enum Modes {
    TEXT_40_25_8_8_BW       = 0,
    TEXT_40_25_8_8_16       = 1,
    TEXT_80_25_8_8_BW       = 2,
    TEXT_80_25_8_8_16       = 3,
    TEXT_80_25_9_14_MONO    = 7,
    GRFX_320_200_4          = 4,
    GRFX_320_200_BW         = 5,
    GRFX_640_200_2          = 6,
    GRFX_160_200_16         = 8,
    GRFX_320_200_16         = 9,
    GRFX_640_200_4          = 0xA,
    GRFX_EGA_320_200_16     = 0xD,
    GRFX_EGA_640_200_16     = 0xE,
    GRFX_EGA_640_350_2      = 0xF,
    GRFX_EGA_640_350_16     = 0x10,
    GRFX_MAX_RESOLUTION     = 0xDF,
    GRFX_MAX_COLORS         = 0xEF,
    GRFX_TGA_640_200_16     = 0xFF
};


/**
 *
 *   See. https://mirror.cs.msu.ru/oldlinux.org/Linux.old/docs/interrupts/int-html/rb-0069.htm
 *
 */
class ModeTest {
public:

    ModeTest();
    ~ModeTest();

    bool set_mode(Modes mode);
    const char* get_adapter();
    const char* get_monitor();
    short get_mode() {
        return vc_.mode;
    }

    void generate_colorbars();
    void generate_box();
    void generate_text();
    void mode_info();
    bool is_grfx_mode() {
        return graphics_mode;
    }

    //! true when the current mode was set with a raw INT 10h call instead of
    //! the Watcom graph library (PCjr/Tandy modes 8, 9 and 0Ah)
    bool is_raw_mode() {
        return raw_mode_;
    }


    bool update_pattern(int pattern = -1);

    Modes get_next_mode();

    short get_last_pattern() {
        return last_pattern;
    }

private:
    static const unsigned char NUM_PATTERNS = 4;
    static const unsigned char NUM_MODES=18;
    bool graphics_mode;
    short next_pattern;    //what -1 (the next one) shows
    short last_pattern;    //what is on the screen now
    videoconfig vc_;

    void dump_video_cfg();

    // ---- raw INT 10h / direct video memory support ------------------------
    //
    // The Watcom graph library has no driver for the PCjr/Tandy modes 8, 9
    // and 0Ah, so these modes are set with INT 10h and drawn by writing the
    // display memory at B800 directly.  A raw mode set is invisible to the
    // library, so vc_ is filled in by hand for these modes and none of the
    // library's drawing calls are used while raw_mode_ is true.
    bool raw_mode_;

    //! set a mode with INT 10h and read it back with AH=0Fh. returns false if
    //! the BIOS did not end up in the requested mode.  fills in vc_ on success.
    bool raw_set_mode(short bios_mode);

    //! plot one pixel using the display memory layout of the current raw mode
    void raw_plot(short x, short y, unsigned char colour);

    //! fill a rectangle (inclusive coordinates, clipped to the screen)
    void raw_fill_rect(short x1, short y1, short x2, short y2, unsigned char colour);

    void raw_clear();

    //! text output through the BIOS teletype call (works in graphics modes)
    void raw_print(const char* text);

    void raw_mode_info();
    void raw_generate_box();
    void raw_generate_colorbars();
};


#endif
