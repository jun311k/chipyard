// 베어메탈 스타트업.
//
// 부트롬(sdboot)이 SD 섹터34의 payload 를 0x80000000 으로 복사한 뒤 그리로 점프한다:
//     csrr a0, mhartid ; la a1, dtb ; li s1, PAYLOAD_DEST ; jr s1
// 즉 진입 시 M-mode, a0=hartid, a1=dtb (여기선 둘 다 안 쓴다).
// 링커 스크립트가 .text.init 을 맨 앞에 두므로 _start 가 정확히 0x80000000 이다.

	.section .text.init, "ax", @progbits
	.option norvc
	.globl _start
_start:
	// 싱글코어지만 방어적으로 hart0 만 진행시킨다
	csrr	t0, mhartid
	bnez	t0, park

	// gp 설정. la 는 linker relaxation 대상이라 norelax 로 감싸야 한다
	// (안 그러면 gp 를 gp 기준으로 계산하려 들어 값이 깨진다)
.option push
.option norelax
	la	gp, __global_pointer$
.option pop

	la	sp, _sp

	// FPU + 벡터 활성화. 리셋 직후 mstatus.FS/VS=Off(00) 라 해당 명령이
	// illegal instruction 으로 트랩난다.
	//   0x2000 = FS(bit14:13) Initial — rv64imafdc 전 구성 공통
	//   0x0200 = VS(bit10:9)  Initial — Saturn 구성(RocketMotorSaturnVCU118Config)용.
	//            벡터 유닛 없는 구성에서 VS 는 WARL 하드와이어 0 이라 써도 무해하다.
	li	t0, 0x2200
	csrs	mstatus, t0
	fscsr	zero			// 라운딩 모드 = RNE, 예외 플래그 클리어

	// .bss 0 초기화 (링커 스크립트가 8바이트 정렬을 보장)
	la	t0, _fbss
	la	t1, _ebss
1:	bgeu	t0, t1, 2f
	sd	zero, 0(t0)
	addi	t0, t0, 8
	j	1b
2:
	call	main
	// main 은 돌아오지 않지만, 돌아오면 park 로 떨어진다

park:
	wfi
	j	park
