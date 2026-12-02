# Firmware for the PicoRV32 (RV32IMC + Zfinx floating point on the co-processor port), clang + lld
CC = clang --target=riscv32 -march=rv32imc_zfinx -mabi=ilp32
CFLAGS = -Oz -flto -ffreestanding -fno-builtin -nostdlib -ffp-contract=off -fno-math-errno -Wall -Wno-unused-function -mrelax -fno-pic -msave-restore
SRC = start.S main.c ui.c view.c pg_explore.c pg_match.c pg_state.c pg_bench.c pg_accel.c pg_help.c text.c gfx.c \
      run.c sim.c eng.c ekf.c fast.c grid.c graph.c explore.c la.c fmath.c log.c
RAMSIZE = 57344

all: firmware.hex

firmware.elf: $(SRC) *.h link.ld
	$(CC) $(CFLAGS) -T link.ld -fuse-ld=lld -Wl,--gc-sections -o $@ $(SRC)

firmware.bin: firmware.elf
	@python3 -c "import sys,subprocess; e=int([l.split()[0] for l in subprocess.check_output(['llvm-nm','$<']).decode().splitlines() if l.endswith(' _bss_end')][0],16); print('stack space',$(RAMSIZE)-e,'bytes'); sys.exit($(RAMSIZE)-e<1536)"
	llvm-objcopy -O binary $< $@

firmware.hex: firmware.bin
	python3 ../tools/bin2hex.py $< ../rtl/fw 14336
	python3 ../tools/gen_init.py ram
	@llvm-size firmware.elf
	touch firmware.hex

clean:
	rm -f firmware.elf firmware.bin firmware.hex
