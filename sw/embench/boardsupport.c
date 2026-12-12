/* Embench на Duo-RV: такты между start_trigger и stop_trigger печатаются строкой "CYCLES n". */
#include <stdint.h>
#include "support.h"

#define CYCLE (*(volatile uint32_t *)0x10000008)
#define PUTC  (*(volatile uint32_t *)0x10000004)

static uint32_t t0;

static void put_str (const char *s) { while (*s) PUTC = (uint32_t)*s++; }
static void put_dec (uint32_t v)
{
  char b[12]; int n = 0;
  do { b[n++] = '0' + v % 10; v /= 10; } while (v);
  while (n) PUTC = (uint32_t)b[--n];
}

void initialise_board (void) {}
void __attribute__ ((noinline)) start_trigger (void) { t0 = CYCLE; }
void __attribute__ ((noinline)) stop_trigger (void)
{
  uint32_t t = CYCLE - t0;
  put_str ("CYCLES "); put_dec (t); put_str ("\n");
}

/* заглушки для newlib: программ с файлами и выходом в Embench нет */
void *_sbrk (int incr) { extern char _end; static char *h = &_end; char *p = h; h += incr; return p; }
void _exit (int c) { (void)c; for (;;); }
int _write (int f, const void *b, int n) { (void)f; (void)b; return n; }
int _close (int f) { (void)f; return -1; }
int _fstat (int f, void *s) { (void)f; (void)s; return 0; }
int _isatty (int f) { (void)f; return 1; }
int _lseek (int f, int o, int w) { (void)f; (void)o; (void)w; return 0; }
int _read (int f, void *b, int n) { (void)f; (void)b; (void)n; return 0; }
int _kill (int p, int s) { (void)p; (void)s; return -1; }
int _getpid (void) { return 1; }
