/* Проверка двухъядерности: атомарный счётчик, спинлок на LR/SC, передача сообщения с fence, барьер. */
#define N 300
static volatile int counter;          /* только атомарные инкременты */
static volatile int locked_counter;   /* обычный ++ под спинлоком */
static volatile int lock;
static volatile int data, flag, got;
static volatile int bar_count, bar_sense;

static void putc_(char c) { *(volatile char *)0x10000004 = c; }
static void puts_(const char *s) { while (*s) putc_(*s++); }

static void spin_lock(volatile int *l) {
  int tmp, one = 1;
  __asm__ volatile(
    "1: lr.w %0, (%1)\n"
    "   bnez %0, 1b\n"
    "   sc.w %0, %2, (%1)\n"
    "   bnez %0, 1b\n"
    "   fence\n"
    : "=&r"(tmp) : "r"(l), "r"(one) : "memory");
}
static void spin_unlock(volatile int *l) { __asm__ volatile("fence" ::: "memory"); *l = 0; }

static void barrier(int hart) {
  static volatile int sense_local[2];
  int s = !sense_local[hart];
  sense_local[hart] = s;
  if (__atomic_add_fetch(&bar_count, 1, __ATOMIC_SEQ_CST) == 2) {
    bar_count = 0;
    __asm__ volatile("fence" ::: "memory");
    bar_sense = s;
  } else {
    while (bar_sense != s) ;
  }
  __asm__ volatile("fence" ::: "memory");
}

int smp_main(int hart) {
  for (int i = 0; i < N; i++) __atomic_fetch_add(&counter, 1, __ATOMIC_SEQ_CST);
  for (int i = 0; i < N; i++) { spin_lock(&lock); locked_counter = locked_counter + 1; spin_unlock(&lock); }
  barrier(hart);
  if (hart == 0) { data = 12345; __asm__ volatile("fence" ::: "memory"); flag = 1; }
  else { while (!flag) ; __asm__ volatile("fence" ::: "memory"); got = data; }
  barrier(hart);
  if (hart != 0) return 0;
  int err = 0;
  if (counter != 2 * N) err = 2;
  else if (locked_counter != 2 * N) err = 3;
  else if (got != 12345) err = 4;
  puts_(err ? "SMP: ошибка\n" : "SMP: счётчик, спинлок и сообщение между ядрами — верно\n");
  return err;
}
