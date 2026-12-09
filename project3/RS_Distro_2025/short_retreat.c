/* One representative v76 angled release, without camera or match control. */
#include "btcomm.h"
#include <time.h>

int main(void)
{
    if (BT_open("00:16:53:55:FF:85") != 0) return 1;
    int ok = BT_chase_brake() == 0;
    if (ok) {
        fprintf(stderr, "One short retreat: B=+16 C=+64, 140 ms.\n");
        ok = BT_timed_motor_pair(MOTOR_B, 16, MOTOR_C, 64, 140) == 0;
        if (ok) {
            struct timespec settle = {0, 200000000L};
            while (nanosleep(&settle, &settle) < 0 && errno == EINTR) {}
        }
    }
    int stopped = BT_chase_brake() == 0;
    BT_close();
    if (!ok || !stopped) return 1;
    puts("Done. Brake acknowledged.");
    return 0;
}
