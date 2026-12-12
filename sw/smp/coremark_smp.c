/* Оба ядра одновременно гоняют CoreMark, каждое на своём стеке. */
int main(int argc, char *argv[]);
int smp_main(int hart) { (void)hart; main(0, 0); return 0; }
