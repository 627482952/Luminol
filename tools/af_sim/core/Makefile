CC      ?= gcc
CFLAGS  ?= -O3 -march=native -std=c11 -Wall -Wextra -Werror -pthread
LDFLAGS ?= -lm -pthread -ldl

OUT_DIR := ../../../build/af_sim
SRCS    := afsim_lenses.c afsim_optics.c afsim_scene2d.c afsim_scenarios.c afsim_ood.c afsim_baselines.c afsim_runner.c
HDRS    := afsim_candidate_abi.h afsim_types.h

.PHONY: all clean

all: $(OUT_DIR)/afsim $(OUT_DIR)/libafsim.so

$(OUT_DIR):
	mkdir -p $(OUT_DIR)

$(OUT_DIR)/afsim: $(SRCS) $(HDRS) | $(OUT_DIR)
	$(CC) $(CFLAGS) -DAFSIM_BUILD_CLI $(SRCS) -o $@ $(LDFLAGS)

$(OUT_DIR)/libafsim.so: $(SRCS) $(HDRS) | $(OUT_DIR)
	$(CC) $(CFLAGS) -shared -fPIC $(SRCS) -o $@ $(LDFLAGS)

clean:
	rm -f $(OUT_DIR)/afsim $(OUT_DIR)/libafsim.so
