/* Runs the Electron RTL in place of Elkulator's own 6502, ULA and main RAM. */
#ifdef __cplusplus
extern "C" {
#endif

extern int rtlmode;
int rtl_option(const char *name, const char *value); /* returns whether it is one */
void rtl_reset(int power_on);
void rtl_run_frame();

#ifdef __cplusplus
}
#endif
