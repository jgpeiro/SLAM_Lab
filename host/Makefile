# PC builds: slam_cli (runs without the UI), slam_host (the whole firmware with the renderer model)
CFLAGS = -O2 -Wall -Wno-unused-function -DHOST -ffp-contract=off -fno-math-errno -msse2 -I../fw
ALG = ../fw/fp.c ../fw/fmath.c ../fw/la.c ../fw/run.c ../fw/sim.c ../fw/eng.c ../fw/ekf.c ../fw/fast.c ../fw/grid.c \
      ../fw/graph.c ../fw/explore.c ../fw/log.c ../fw/gfx.c slam_model.c
slam_cli: slam_cli.c $(ALG) *.h ../fw/*.h
	gcc $(CFLAGS) -o $@ slam_cli.c $(ALG) -lm

UI = ../fw/ui.c ../fw/view.c ../fw/pg_explore.c ../fw/pg_match.c ../fw/pg_state.c ../fw/pg_bench.c ../fw/pg_accel.c \
     ../fw/pg_help.c ../fw/text.c
slam_host: main_host.c raster.c $(ALG) $(UI) *.h ../fw/*.h
	gcc $(CFLAGS) -o $@ main_host.c raster.c $(ALG) $(UI) -lm
