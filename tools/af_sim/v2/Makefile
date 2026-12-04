CC ?= gcc
CFLAGS ?= -O3 -std=c11 -Wall -Wextra -Werror

all: afsim_v2

afsim_v2: afsim_v2.c retro_cores.h ../../../plugins/afnx_core.h
	$(CC) $(CFLAGS) afsim_v2.c -lm -o afsim_v2

clean:
	rm -f afsim_v2
