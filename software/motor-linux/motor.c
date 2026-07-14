// 리눅스 유저공간에서 모터 MMIO(0x4000)를 /dev/mem으로 직접 제어.
// 드라이버 불필요. 물리주소를 mmap해서 레지스터에 write.
//
// 빌드: riscv64-unknown-linux-gnu-gcc -static -O2 motor.c -o motor_linux
// 실행(리눅스 콘솔): ./motor_linux [duty] [dir]
//   duty: PWM high 클럭수 (기본 2500), dir: 0=정회전/1=역회전 (기본 0)
//   duty=0 이면 정지.
//
// 레지스터: 0x4000 CTRL(bit0=en,bit1=dir), 0x4004 DUTY, 0x4008 PERIOD, 0x400C COUNT

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>

#define MOTOR_BASE 0x4000UL
#define MAP_SIZE   0x1000UL   // 4KB 페이지

// 워드 인덱스 (offset/4)
#define CTRL   0
#define DUTY   1
#define PERIOD 2
#define COUNT  3

int main(int argc, char **argv)
{
    unsigned duty = (argc > 1) ? (unsigned)strtoul(argv[1], 0, 0) : 2500;
    unsigned dir  = (argc > 2) ? (unsigned)strtoul(argv[2], 0, 0) : 0;

    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) { perror("open /dev/mem"); return 1; }

    volatile uint32_t *r = mmap(NULL, MAP_SIZE, PROT_READ | PROT_WRITE,
                                MAP_SHARED, fd, MOTOR_BASE);
    if (r == MAP_FAILED) { perror("mmap"); return 1; }

    r[PERIOD] = 5000;                 // 75MHz/5000 = 15kHz
    r[DUTY]   = duty;
    r[CTRL]   = duty ? (1u | (dir ? 2u : 0u)) : 0u;  // duty=0이면 정지

    printf("motor set: CTRL=0x%x DUTY=%u PERIOD=%u  (COUNT=%u, 두번읽어 변하면 동작중)\n",
           r[CTRL], r[DUTY], r[PERIOD], r[COUNT]);

    munmap((void *)r, MAP_SIZE);
    close(fd);
    return 0;
}
