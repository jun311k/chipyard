#include <stdio.h>

int main() {
    const int N = 8;

    float a[8] = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f};
    float b[8] = {10.0f, 20.0f, 30.0f, 40.0f, 50.0f, 60.0f, 70.0f, 80.0f};
    float out[8] = {0.0f};

    __asm__ volatile (
        "vsetivli zero, 8, e32, m1, ta, ma\n\t"
        "vle32.v v1, (%0)\n\t"
        "vle32.v v2, (%1)\n\t"
        "vfadd.vv v3, v1, v2\n\t"
        "vse32.v v3, (%2)\n\t"
        :
        : "r"(a), "r"(b), "r"(out)
        : "v1", "v2", "v3", "memory"
    );

    for (int i = 0; i < N; i++) {
        printf("out[%d] = %.6f\n", i, out[i]);
    }
    fflush(stdout);
    return 0;
}