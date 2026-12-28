/* The parts of the Allegro 4 API that Elkulator uses, on top of Allegro 5. */
#include <stdio.h>
#include <ctype.h>

#ifdef __APPLE__
#include <CoreGraphics/CoreGraphics.h>
#endif
#include <allegro5/allegro.h>
#include <allegro5/allegro_font.h>
#include <allegro5/allegro_native_dialog.h>

#undef main
#include "allegro.h"

BITMAP *screen;
volatile char key[128];
volatile int mouse_x, mouse_y, mouse_b;
JOYSTICK_INFO joy[8];
int num_joysticks;
MENU *active_menu;

static ALLEGRO_DISPLAY *display;
static ALLEGRO_BITMAP *texture;
static ALLEGRO_EVENT_QUEUE *queue;
static ALLEGRO_FONT *font;
static void (*close_callback)(void);
static int color_depth = 8;
static uint32_t palette[256];
static int keys_waiting;
static double view_x, view_y, view_scale = 1;

/* -------------------------------------------------------------- Events */

static void (*timer_proc)(void);
static double timer_period, timer_next;

#define MAX_ITEMS 128
static struct { MENU *item; ALLEGRO_MENU *parent; } items[MAX_ITEMS];
static int num_items;
static ALLEGRO_MENU *menu_bar;
static void (*menu_update)(void);
static int clicks[16], num_clicks, in_dialog, closing;

/* -1 for keys that Allegro 4 doesn't have. */
static int keycode(int k)
{
        /* The same numbers as Allegro 4, but modifiers are 100 higher. */
        if (k >= ALLEGRO_KEY_LSHIFT) k -= ALLEGRO_KEY_LSHIFT - KEY_LSHIFT;
        else if (k >= KEY_LSHIFT) return -1;
        return k < 1 || k > 127 ? -1 : k;
}

static void release_keys(void)
{
        memset((void *)key, 0, sizeof key);
        mouse_b = 0;
}

static void present(void)
{
        if (!display || !texture) return;
        ALLEGRO_LOCKED_REGION *r = al_lock_bitmap(texture, ALLEGRO_PIXEL_FORMAT_ARGB_8888, ALLEGRO_LOCK_WRITEONLY);
        if (r)
        {
                for (int y = 0; y < screen->h; y++)
                {
                        const uint32_t *s = (uint32_t *)screen->line[y];
                        uint32_t *d = (uint32_t *)((char *)r->data + y * r->pitch);
                        for (int x = 0; x < screen->w; x++) d[x] = s[x] | 0xFF000000u;
                }
                al_unlock_bitmap(texture);
        }
        const double dw = al_get_display_width(display), dh = al_get_display_height(display);
        view_scale = dw / screen->w < dh / screen->h ? dw / screen->w : dh / screen->h;
        view_x = (dw - screen->w * view_scale) / 2;
        view_y = (dh - screen->h * view_scale) / 2;
        al_clear_to_color(al_map_rgb(0, 0, 0));
        al_draw_scaled_bitmap(texture, 0, 0, screen->w, screen->h, view_x, view_y,
                              screen->w * view_scale, screen->h * view_scale, 0);
        al_flip_display();
}

static void pump(void)
{
        ALLEGRO_EVENT e;
        int k;
        while (queue && al_get_next_event(queue, &e)) switch (e.type)
        {
                case ALLEGRO_EVENT_KEY_DOWN:
                if ((k = keycode(e.keyboard.keycode)) > 0) key[k] = 1;
                keys_waiting++;
                break;
                case ALLEGRO_EVENT_KEY_UP:
                if ((k = keycode(e.keyboard.keycode)) > 0) key[k] = 0;
                break;
                case ALLEGRO_EVENT_DISPLAY_SWITCH_OUT: /* we won't see keys being released */
                release_keys();
                break;
                case ALLEGRO_EVENT_DISPLAY_CLOSE:
                closing = 1;
                if (close_callback) close_callback();
                break;
                case ALLEGRO_EVENT_DISPLAY_RESIZE:
                al_acknowledge_resize(e.display.source);
                break;
                case ALLEGRO_EVENT_MOUSE_AXES:
                case ALLEGRO_EVENT_MOUSE_BUTTON_DOWN:
                case ALLEGRO_EVENT_MOUSE_BUTTON_UP:
                mouse_x = (int)((e.mouse.x - view_x) / view_scale);
                mouse_y = (int)((e.mouse.y - view_y) / view_scale);
                if (e.type == ALLEGRO_EVENT_MOUSE_BUTTON_DOWN) mouse_b |= 1 << (e.mouse.button - 1);
                if (e.type == ALLEGRO_EVENT_MOUSE_BUTTON_UP) mouse_b &= ~(1 << (e.mouse.button - 1));
                break;
                case ALLEGRO_EVENT_MENU_CLICK:
                if (!in_dialog && num_clicks < 16) clicks[num_clicks++] = (int)e.user.data1;
                break;
        }
        if (timer_proc)
        {
                const double now = al_get_time();
                if (now - timer_next > 1) timer_next = now; /* we were asleep */
                for (; timer_next <= now; timer_next += timer_period) timer_proc();
        }
}

int allegro_init(void)
{
        if (!al_init()) return -1;
        al_init_font_addon();
        al_init_native_dialog_addon();
        font = al_create_builtin_font();
        queue = al_create_event_queue();
        al_register_event_source(queue, al_get_default_menu_event_source());
        return font && queue ? 0 : -1;
}

void allegro_exit(void) { al_uninstall_system(); }
void set_close_button_callback(void (*proc)(void)) { close_callback = proc; }
int install_timer(void) { return 0; }
int set_display_switch_mode(int mode) { (void)mode; return 0; }

int install_int_ex(void (*proc)(void), long ms)
{
        timer_period = ms / 1000.0;
        timer_next = al_get_time() + timer_period;
        timer_proc = proc;
        return 0;
}

void rest(unsigned int ms)
{
        al_rest(ms / 1000.0);
        pump();
}

int install_keyboard(void)
{
        if (!al_install_keyboard()) return -1;
        al_register_event_source(queue, al_get_keyboard_event_source());
        return 0;
}
int keyboard_needs_poll(void) { return 1; }
int poll_keyboard(void)
{
        al_rest(0.005);
        pump();
        return 0;
}
int keypressed(void) { pump(); return keys_waiting > 0; }
int readkey(void) { if (keys_waiting) keys_waiting--; return 0; }

int install_mouse(void)
{
        if (al_is_mouse_installed()) return 0;
        if (!al_install_mouse()) return -1;
        al_register_event_source(queue, al_get_mouse_event_source());
        return 0;
}
void show_mouse(BITMAP *b) { (void)b; }

int install_joystick(int type)
{
        (void)type;
        return al_install_joystick() ? poll_joystick() : -1;
}

int poll_joystick(void)
{
        if (!al_is_joystick_installed()) return -1;
        al_reconfigure_joysticks();
        num_joysticks = al_get_num_joysticks();
        if (num_joysticks > 8) num_joysticks = 8;
        memset(joy, 0, sizeof joy);
        for (int i = 0; i < num_joysticks; i++)
        {
                ALLEGRO_JOYSTICK *j = al_get_joystick(i);
                ALLEGRO_JOYSTICK_STATE s;
                if (!j) continue;
                al_get_joystick_state(j, &s);
                for (int a = 0; a < 2; a++) joy[i].stick[0].axis[a].pos = (int)(s.stick[0].axis[a] * 128);
                joy[i].num_buttons = al_get_joystick_num_buttons(j);
                if (joy[i].num_buttons > 32) joy[i].num_buttons = 32;
                for (int n = 0; n < joy[i].num_buttons; n++) joy[i].button[n].b = s.button[n] != 0;
        }
        return 0;
}

/* ------------------------------------------------------------- Bitmaps */

int desktop_color_depth(void) { return 32; }
void set_color_depth(int depth) { color_depth = depth; }

void set_palette(const PALETTE p)
{
        for (int c = 0; c < 8; c++) /* elkpal only has eight entries */
                palette[c] = makecol(p[c].r * 255 / 63, p[c].g * 255 / 63, p[c].b * 255 / 63);
}

BITMAP *create_bitmap_ex(int depth, int w, int h)
{
        BITMAP *b = calloc(1, sizeof *b);
        const int pitch = w * depth / 8;
        b->w = b->cr = w;
        b->h = b->cb = h;
        b->clip = 1;
        b->depth = depth;
        b->owned = 1;
        b->dat = calloc(h, pitch);
        b->line = malloc(h * sizeof *b->line);
        for (int y = 0; y < h; y++) b->line[y] = (unsigned char *)b->dat + y * pitch;
        return b;
}

BITMAP *create_bitmap(int w, int h) { return create_bitmap_ex(color_depth, w, h); }

BITMAP *create_sub_bitmap(BITMAP *parent, int x, int y, int w, int h)
{
        if (x < 0 || y < 0 || x >= parent->w || y >= parent->h) return NULL;
        BITMAP *b = calloc(1, sizeof *b);
        *b = *parent;
        b->owned = 0;
        b->w = b->cr = w < parent->w - x ? w : parent->w - x;
        b->h = b->cb = h < parent->h - y ? h : parent->h - y;
        b->line = malloc(b->h * sizeof *b->line);
        for (int i = 0; i < b->h; i++) b->line[i] = parent->line[y + i] + x * b->depth / 8;
        b->dat = b->line[0];
        return b;
}

void destroy_bitmap(BITMAP *b)
{
        if (!b) return;
        if (b->owned) free(b->dat);
        free(b->line);
        free(b);
}

void clear_bitmap(BITMAP *b)
{
        for (int y = 0; y < b->h; y++) memset(b->line[y], 0, b->w * b->depth / 8);
        if (b == screen) present();
}

void blit(BITMAP *src, BITMAP *dst, int sx, int sy, int dx, int dy, int w, int h)
{
        int skip = 0;
        if (sx < 0 && -sx > skip) skip = -sx;
        if (dx < 0 && -dx > skip) skip = -dx;
        sx += skip; dx += skip; w -= skip;
        skip = 0;
        if (sy < 0 && -sy > skip) skip = -sy;
        if (dy < 0 && -dy > skip) skip = -dy;
        sy += skip; dy += skip; h -= skip;
        if (w > src->w - sx) w = src->w - sx;
        if (w > dst->w - dx) w = dst->w - dx;
        if (h > src->h - sy) h = src->h - sy;
        if (h > dst->h - dy) h = dst->h - dy;
        if (w > 0) for (int y = 0; y < h; y++)
        {
                const unsigned char *s = src->line[sy + y] + sx * src->depth / 8;
                unsigned char *d = dst->line[dy + y] + dx * dst->depth / 8;
                if (src->depth == dst->depth) memmove(d, s, w * src->depth / 8);
                else if (src->depth == 8)
                        for (int x = 0; x < w; x++) ((uint32_t *)d)[x] = palette[s[x]];
        }
        if (dst == screen)
        {
                present();
                pump();
        }
}

void stretch_blit(BITMAP *src, BITMAP *dst, int sx, int sy, int sw, int sh, int dx, int dy, int dw, int dh)
{
        for (int y = 0; y < dh; y++) for (int x = 0; x < dw; x++)
                blit(src, dst, sx + x * sw / dw, sy + y * sh / dh, dx + x, dy + y, 1, 1);
}

/* Allegro sizes windows in pixels, which are half as big on a Retina screen. */
static int pixel_scale(void)
{
        int scale = 1;
#ifdef __APPLE__
        CGDisplayModeRef m = CGDisplayCopyDisplayMode(CGMainDisplayID());
        if (m) scale = (int)(CGDisplayModeGetPixelWidth(m) / CGDisplayModeGetWidth(m));
        CGDisplayModeRelease(m);
#endif
        return scale > 1 ? scale : 1;
}

int set_gfx_mode(int card, int w, int h, int v_w, int v_h)
{
        (void)v_w; (void)v_h;
        const int full = card == GFX_AUTODETECT_FULLSCREEN;
        if (!display)
        {
                al_set_new_display_flags(ALLEGRO_WINDOWED | ALLEGRO_RESIZABLE);
                al_set_new_display_option(ALLEGRO_VSYNC, 2, ALLEGRO_SUGGEST); /* we run at 50Hz */
                al_set_new_window_title("Elkulator");
                display = al_create_display(w * pixel_scale(), h * pixel_scale());
                if (!display) return -1;
                al_register_event_source(queue, al_get_display_event_source(display));
                if (menu_bar) al_set_display_menu(display, menu_bar);
        }
        al_set_display_flag(display, ALLEGRO_FULLSCREEN_WINDOW, full);
        destroy_bitmap(screen);
        screen = create_bitmap_ex(32, w, h);
        if (texture) al_destroy_bitmap(texture);
        al_set_new_bitmap_flags(ALLEGRO_VIDEO_BITMAP | ALLEGRO_MIN_LINEAR | ALLEGRO_MAG_LINEAR);
        texture = al_create_bitmap(w, h);
        release_keys();
        present();
        return texture ? 0 : -1;
}

int save_bmp(const char *filename, BITMAP *b, const RGB *pal)
{
        (void)pal;
        const int pitch = (b->w * 3 + 3) & ~3;
        const uint32_t size = pitch * b->h;
        const uint32_t header[13] = {size + 54, 0, 54, 40, b->w, b->h, 1 | 24 << 16, 0, size, 2835, 2835, 0, 0};
        FILE *f = fopen(filename, "wb");
        unsigned char *row = calloc(1, pitch);
        if (f)
        {
                fwrite("BM", 1, 2, f);
                fwrite(header, 4, 13, f);
                for (int y = b->h - 1; y >= 0; y--)
                {
                        for (int x = 0; x < b->w; x++)
                        {
                                const uint32_t c = b->depth == 8 ? palette[b->line[y][x]] : ((uint32_t *)b->line[y])[x];
                                row[x * 3] = c;
                                row[x * 3 + 1] = c >> 8;
                                row[x * 3 + 2] = c >> 16;
                        }
                        fwrite(row, 1, pitch, f);
                }
        }
        free(row);
        return !f || fclose(f);
}

/* -------------------------------------------------------------- Samples */

static uint32_t get32(const unsigned char *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

SAMPLE *load_wav(const char *filename)
{
        FILE *f = fopen(filename, "rb");
        if (!f) return NULL;
        unsigned char h[12], c[8], fmt[16] = {0};
        SAMPLE *s = NULL;
        if (fread(h, 1, 12, f) == 12 && !memcmp(h, "RIFF", 4) && !memcmp(h + 8, "WAVE", 4))
        while (!s && fread(c, 1, 8, f) == 8)
        {
                const uint32_t len = get32(c + 4);
                const long next = ftell(f) + len + (len & 1);
                if (!memcmp(c, "fmt ", 4) && len >= 16) { if (fread(fmt, 1, 16, f) != 16) break; }
                else if (!memcmp(c, "data", 4))
                {
                        const int channels = fmt[2], bits = fmt[14], frame = channels * bits / 8;
                        if (fmt[0] != 1 || !channels || (bits != 8 && bits != 16)) break;
                        unsigned char *raw = malloc(len + 1);
                        const size_t frames = fread(raw, 1, len, f) / frame;
                        s = calloc(1, sizeof *s);
                        s->bits = 16;
                        s->freq = get32(fmt + 4);
                        s->len = frames;
                        uint16_t *out = s->data = malloc(frames * 2 + 2);
                        for (size_t i = 0; i < frames; i++) /* left channel */
                                out[i] = bits == 8 ? raw[i * frame] << 8
                                                   : (raw[i * frame] | raw[i * frame + 1] << 8) ^ 0x8000;
                        free(raw);
                }
                fseek(f, next, SEEK_SET);
        }
        fclose(f);
        return s;
}

void destroy_sample(SAMPLE *s)
{
        if (s) free(s->data);
        free(s);
}

/* ---------------------------------------------------------------- Files */

void get_executable_name(char *out, int size)
{
        ALLEGRO_PATH *p = al_get_standard_path(ALLEGRO_EXENAME_PATH);
        snprintf(out, size, "%s", p ? al_path_cstr(p, '/') : "");
        al_destroy_path(p);
}

char *get_filename(const char *path)
{
        const char *slash = strrchr(path, '/');
        return (char *)(slash ? slash + 1 : path);
}

char *get_extension(const char *path)
{
        char *name = get_filename(path), *dot = strrchr(name, '.');
        return dot ? dot + 1 : name + strlen(name);
}

int file_select_ex(const char *message, char *path, const char *ext, int size, int w, int h)
{
        (void)w; (void)h;
        const int save = !strncmp(message, "Please enter", 12);
        char patterns[256] = "", exts[128];
        snprintf(exts, sizeof exts, "%s", ext);
        for (char *e = strtok(exts, ";"); e; e = strtok(NULL, ";"))
        {
                char lower[16];
                int i = 0;
                for (; e[i] && i < 15; i++) lower[i] = tolower(e[i]);
                lower[i] = 0;
                const size_t n = strlen(patterns);
                snprintf(patterns + n, sizeof patterns - n, "%s*.%s;*.%s", n ? ";" : "", lower, e);
        }
        ALLEGRO_FILECHOOSER *c = al_create_native_file_dialog(path, message, patterns,
                save ? ALLEGRO_FILECHOOSER_SAVE : ALLEGRO_FILECHOOSER_FILE_MUST_EXIST);
        int ok = c && al_show_native_file_dialog(display, c) && al_get_native_file_dialog_count(c) > 0;
        if (ok)
        {
                const char *chosen = al_get_native_file_dialog_path(c, 0);
                if (strlen(chosen) >= (size_t)size)
                {
                        al_show_native_message_box(display, "Elkulator", "That path is too long.", chosen, NULL, ALLEGRO_MESSAGEBOX_ERROR);
                        ok = 0;
                }
                else strcpy(path, chosen);
        }
        al_destroy_native_file_dialog(c);
        release_keys();
        return ok;
}

/* ---------------------------------------------------------------- Menus */

static ALLEGRO_MENU *build_menu(MENU *m)
{
        ALLEGRO_MENU *menu = al_create_menu();
        for (; m->text; m++)
        {
                char text[128];
                int n = 0;
                for (const char *s = m->text; *s && n < 127; s++) if (*s != '&') text[n++] = *s;
                text[n] = 0;
                if (m->child) al_append_menu_item(menu, text, 0, 0, NULL, build_menu(m->child));
                else if (num_items < MAX_ITEMS)
                {
                        items[num_items].item = m;
                        items[num_items].parent = menu;
                        num_items++;
                        al_append_menu_item(menu, text, num_items, ALLEGRO_MENU_ITEM_CHECKBOX, NULL, NULL);
                }
        }
        return menu;
}

static void update_menu(void)
{
        menu_update();
        for (int i = 0; i < num_items; i++)
                al_set_menu_item_flags(items[i].parent, i + 1, ALLEGRO_MENU_ITEM_CHECKBOX |
                        (items[i].item->flags & D_SELECTED ? ALLEGRO_MENU_ITEM_CHECKED : 0));
}

void compat_set_menu(MENU *menu, void (*update)(void))
{
        menu_update = update;
        menu_bar = build_menu(menu);
        update_menu();
        if (display) al_set_display_menu(display, menu_bar);
}

void compat_run_menu(void)
{
        if (!num_clicks) return;
        const int depth = color_depth;
        color_depth = 32; /* for the dialogs, which save what's behind them */
        for (int i = 0; i < num_clicks; i++)
        {
                if (clicks[i] < 1 || clicks[i] > num_items) continue;
                active_menu = items[clicks[i] - 1].item;
                if (active_menu->proc) active_menu->proc();
        }
        num_clicks = 0;
        color_depth = depth;
        update_menu();
}

/* -------------------------------------------------------------- Dialogs */

static void fill(int x, int y, int w, int h, uint32_t c)
{
        for (int j = y < 0 ? 0 : y; j < y + h && j < screen->h; j++)
                for (int i = x < 0 ? 0 : x; i < x + w && i < screen->w; i++)
                        ((uint32_t *)screen->line[j])[i] = c;
}

static void frame(DIALOG *d, uint32_t fg, uint32_t bg)
{
        fill(d->x, d->y, d->w, d->h, fg);
        fill(d->x + 1, d->y + 1, d->w - 2, d->h - 2, bg);
}

static void text(const char *s, int x, int y, int centre, uint32_t c)
{
        if (centre) x -= al_get_text_width(font, s) / 2;
        const int flags = al_get_new_bitmap_flags();
        al_set_new_bitmap_flags(ALLEGRO_MEMORY_BITMAP);
        const int w = al_get_text_width(font, s) + 1;
        ALLEGRO_BITMAP *t = al_create_bitmap(w, 8), *old = al_get_target_bitmap();
        al_set_new_bitmap_flags(flags);
        al_set_target_bitmap(t);
        al_clear_to_color(al_map_rgb(0, 0, 0));
        al_draw_text(font, al_map_rgb(255, 255, 255), 0, 0, 0, s);
        for (int j = 0; j < 8; j++) for (int i = 0; i < w; i++)
        {
                unsigned char r, g, b;
                al_unmap_rgb(al_get_pixel(t, i, j), &r, &g, &b);
                if (r > 127) fill(x + i, y + j, 1, 1, c);
        }
        al_set_target_bitmap(old);
        al_destroy_bitmap(t);
}

typedef char *(*list_getter)(int index, int *size);

int d_yield_proc(int msg, DIALOG *d, int c) { (void)msg; (void)d; (void)c; return D_O_K; }
int d_menu_proc(int msg, DIALOG *d, int c) { (void)msg; (void)d; (void)c; return D_O_K; }

int d_box_proc(int msg, DIALOG *d, int c)
{
        (void)c;
        if (msg == MSG_DRAW) frame(d, d->fg, d->bg);
        return D_O_K;
}

int d_ctext_proc(int msg, DIALOG *d, int c)
{
        (void)c;
        if (msg == MSG_DRAW) text(d->dp, d->x, d->y, 1, d->fg);
        return D_O_K;
}

int d_button_proc(int msg, DIALOG *d, int c)
{
        (void)c;
        if (msg == MSG_DRAW)
        {
                frame(d, d->fg, d->bg);
                text(d->dp, d->x + d->w / 2, d->y + d->h / 2 - 4, 1, d->fg);
        }
        return msg == MSG_CLICK ? D_CLOSE : D_O_K;
}

int d_list_proc(int msg, DIALOG *d, int c)
{
        int size;
        char *selected = d->dp2;
        (void)c;
        ((list_getter)d->dp)(-1, &size);
        if (msg == MSG_CLICK)
        {
                const int i = (mouse_y - d->y - 4) / 12;
                if (i >= 0 && i < size) selected[i] = !selected[i];
        }
        if (msg == MSG_DRAW || msg == MSG_CLICK)
        {
                frame(d, d->fg, d->bg);
                for (int i = 0; i < size; i++)
                {
                        if (selected[i]) fill(d->x + 2, d->y + 2 + i * 12, d->w - 4, 12, d->fg);
                        text(((list_getter)d->dp)(i, NULL), d->x + 6, d->y + 4 + i * 12, 0, selected[i] ? d->bg : d->fg);
                }
        }
        return D_O_K;
}

int object_message(DIALOG *d, int msg, int c)
{
        const int r = d->proc(msg, d, c);
        if (msg == MSG_DRAW) present();
        return r;
}

DIALOG_PLAYER *init_dialog(DIALOG *d, int focus)
{
        (void)focus;
        DIALOG_PLAYER *p = calloc(1, sizeof *p);
        in_dialog++;
        p->d = d;
        p->closed = -1;
        p->old_mouse = 1;
        for (int i = 0; d[i].proc; i++) d[i].proc(MSG_DRAW, &d[i], 0);
        present();
        return p;
}

int update_dialog(DIALOG_PLAYER *p)
{
        al_rest(0.01);
        pump();
        const int click = (mouse_b & 1) && !p->old_mouse;
        p->old_mouse = mouse_b & 1;
        if (click) for (int i = 0; p->d[i].proc; i++)
        {
                DIALOG *d = &p->d[i];
                if (d->proc == d_box_proc || mouse_x < d->x || mouse_x >= d->x + d->w ||
                    mouse_y < d->y || mouse_y >= d->y + d->h) continue;
                if (d->proc(MSG_CLICK, d, 0) & D_CLOSE) p->closed = i;
                /* A nested dialog may have drawn over this one. */
                for (int j = 0; p->d[j].proc; j++) p->d[j].proc(MSG_DRAW, &p->d[j], 0);
                present();
                p->old_mouse = 1;
                break;
        }
        return p->closed < 0 && !closing;
}

/* Returns the object that closed the dialog; the background box if none did. */
int shutdown_dialog(DIALOG_PLAYER *p)
{
        const int r = p->closed < 0 ? 0 : p->closed;
        free(p);
        in_dialog--;
        return r;
}
