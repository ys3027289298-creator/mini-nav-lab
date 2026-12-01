CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: batch

batch: src/batch.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: batch
	./batch

clean:
	rm -f batch
