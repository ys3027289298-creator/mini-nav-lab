CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: cover

cover: src/cover.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: cover
	./cover

clean:
	rm -f cover
