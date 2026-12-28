/* The parts of the Allegro 4 API that Elkulator uses, on top of Allegro 5.
 *
 * Bitmaps live in ordinary memory, 8 or 32 bits deep.  "screen" is one of them,
 * and is copied to a (resizable) window whenever something is blitted to it.
 */
#ifndef COMPAT_ALLEGRO_H
#define COMPAT_ALLEGRO_H

#include <stdarg.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#ifdef __cplusplus
extern "C" {
#endif

/* On macOS, Cocoa needs the real main thread: allegro_main provides main(). */
#ifdef __APPLE__
#define main _al_mangled_main
int _al_mangled_main(int argc, char **argv);
#endif
#define END_OF_MAIN()

#ifndef TRUE
#define TRUE 1
#define FALSE 0
#endif
#define TRACE(...) ((void)0)

int allegro_init(void);
void allegro_exit(void);
void set_close_button_callback(void (*proc)(void));
void rest(unsigned int ms);
int install_timer(void);
#define MSEC_TO_TIMER(x) (x)
int install_int_ex(void (*proc)(void), long ms);
#define SWITCH_BACKGROUND 0
int set_display_switch_mode(int mode);

/* Fixed point */
typedef int32_t fixed;
static inline fixed itofix(int x) { return (fixed)((uint32_t)x << 16); }
static inline int fixtoi(fixed x) { return (x >> 16) + ((x & 0x8000) >> 15); }
static inline fixed ftofix(double x) { return (fixed)(x * 65536.0 + (x < 0 ? -0.5 : 0.5)); }
static inline fixed fixmul(fixed a, fixed b) { return (fixed)(((int64_t)a * b) >> 16); }

/* Bitmaps */
typedef struct BITMAP
{
        int w, h;
        int clip, cl, cr, ct, cb;
        int depth, owned;
        void *dat;
        unsigned char **line;
} BITMAP;
typedef struct { unsigned char r, g, b, filler; } RGB;
#define PAL_SIZE 256
typedef RGB PALETTE[PAL_SIZE];

extern BITMAP *screen;
#define SCREEN_W (screen->w)
#define SCREEN_H (screen->h)
#define GFX_AUTODETECT_WINDOWED 2
#define GFX_AUTODETECT_FULLSCREEN 1
int desktop_color_depth(void);
void set_color_depth(int depth);
int set_gfx_mode(int card, int w, int h, int v_w, int v_h);
void set_palette(const PALETTE p);
BITMAP *create_bitmap(int w, int h);
BITMAP *create_bitmap_ex(int depth, int w, int h);
BITMAP *create_sub_bitmap(BITMAP *parent, int x, int y, int w, int h);
void destroy_bitmap(BITMAP *b);
void clear_bitmap(BITMAP *b);
#define clear(b) clear_bitmap(b)
void blit(BITMAP *src, BITMAP *dst, int sx, int sy, int dx, int dy, int w, int h);
void stretch_blit(BITMAP *src, BITMAP *dst, int sx, int sy, int sw, int sh, int dx, int dy, int dw, int dh);
int save_bmp(const char *filename, BITMAP *b, const RGB *pal);
static inline int bitmap_color_depth(BITMAP *b) { return b->depth; }
static inline int makecol(int r, int g, int b) { return r << 16 | g << 8 | b; }
static inline int makecol_depth(int depth, int r, int g, int b)
{
        (void)depth;
        return r << 16 | g << 8 | b;
}
#define is_video_bitmap(b) 0
#define is_planar_bitmap(b) 0
#define BYTES_PER_PIXEL(depth) (((depth) + 7) / 8)
#define bmp_select(b) ((void)0)
#define bmp_write_line(b, y) ((uintptr_t)(b)->line[y])
#define bmp_unwrite_line(b) ((void)0)
#define bmp_write32(addr, c) (*(uint32_t *)(addr) = (c))

/* Keyboard */
enum
{
        KEY_A = 1, KEY_B, KEY_C, KEY_D, KEY_E, KEY_F, KEY_G, KEY_H, KEY_I, KEY_J,
        KEY_K, KEY_L, KEY_M, KEY_N, KEY_O, KEY_P, KEY_Q, KEY_R, KEY_S, KEY_T,
        KEY_U, KEY_V, KEY_W, KEY_X, KEY_Y, KEY_Z,
        KEY_0, KEY_1, KEY_2, KEY_3, KEY_4, KEY_5, KEY_6, KEY_7, KEY_8, KEY_9,
        KEY_F12 = 58, KEY_ESC, KEY_TILDE, KEY_MINUS, KEY_EQUALS, KEY_BACKSPACE,
        KEY_TAB, KEY_OPENBRACE, KEY_CLOSEBRACE, KEY_ENTER, KEY_COLON, KEY_QUOTE,
        KEY_BACKSLASH, KEY_BACKSLASH2, KEY_COMMA, KEY_STOP, KEY_SLASH, KEY_SPACE,
        KEY_INSERT, KEY_DEL, KEY_HOME, KEY_END, KEY_PGUP, KEY_PGDN, KEY_LEFT,
        KEY_RIGHT, KEY_UP, KEY_DOWN,
        KEY_SEMICOLON = 103,
        KEY_LSHIFT = 115, KEY_RSHIFT, KEY_LCONTROL, KEY_RCONTROL, KEY_ALT,
        KEY_ALTGR, KEY_LWIN, KEY_RWIN, KEY_MENU, KEY_SCRLOCK, KEY_NUMLOCK,
        KEY_CAPSLOCK, KEY_MAX
};
extern volatile char key[128];
int install_keyboard(void);
int keyboard_needs_poll(void);
int poll_keyboard(void);
int keypressed(void);
int readkey(void);

/* Mouse, in "screen" coordinates */
extern volatile int mouse_x, mouse_y, mouse_b;
int install_mouse(void);
void show_mouse(BITMAP *b);

/* Joysticks */
typedef struct { int pos; } JOYSTICK_AXIS_INFO;
typedef struct { JOYSTICK_AXIS_INFO axis[3]; } JOYSTICK_STICK_INFO;
typedef struct { int b; } JOYSTICK_BUTTON_INFO;
typedef struct
{
        JOYSTICK_STICK_INFO stick[1];
        int num_buttons;
        JOYSTICK_BUTTON_INFO button[32];
} JOYSTICK_INFO;
extern JOYSTICK_INFO joy[8];
extern int num_joysticks;
#define JOY_TYPE_AUTODETECT (-1)
int install_joystick(int type);
int poll_joystick(void);

/* Samples: always 16 bit unsigned mono, whatever the file has */
typedef struct { int bits, stereo, freq; unsigned long len; void *data; } SAMPLE;
SAMPLE *load_wav(const char *filename);
void destroy_sample(SAMPLE *s);

/* Files */
void get_executable_name(char *out, int size);
char *get_filename(const char *path);
char *get_extension(const char *path);
int file_select_ex(const char *message, char *path, const char *ext, int size, int w, int h);

/* Menus: shown as native menus rather than drawn on the screen */
typedef struct MENU
{
        char *text;
        int (*proc)(void);
        struct MENU *child;
        int flags;
        void *dp;
} MENU;
extern MENU *active_menu;
/* update() is called to refresh the D_SELECTED flags. */
void compat_set_menu(MENU *menu, void (*update)(void));
/* Run the handlers of any menu items chosen since the last call. */
void compat_run_menu(void);

/* Dialogs */
typedef struct DIALOG
{
        int (*proc)(int msg, struct DIALOG *d, int c);
        int x, y, w, h;
        int fg, bg;
        int key, flags;
        int d1, d2;
        void *dp, *dp2, *dp3;
} DIALOG;
typedef struct { DIALOG *d; int closed, old_mouse; } DIALOG_PLAYER;
#define D_EXIT 1
#define D_SELECTED 2
#define D_O_K 0
#define D_CLOSE 1
#define MSG_DRAW 3
#define MSG_CLICK 4
int d_yield_proc(int msg, DIALOG *d, int c);
int d_box_proc(int msg, DIALOG *d, int c);
int d_ctext_proc(int msg, DIALOG *d, int c);
int d_button_proc(int msg, DIALOG *d, int c);
int d_list_proc(int msg, DIALOG *d, int c);
int d_menu_proc(int msg, DIALOG *d, int c);
int object_message(DIALOG *d, int msg, int c);
DIALOG_PLAYER *init_dialog(DIALOG *d, int focus);
int update_dialog(DIALOG_PLAYER *p);
int shutdown_dialog(DIALOG_PLAYER *p);

#ifdef __cplusplus
}
#endif
#endif
