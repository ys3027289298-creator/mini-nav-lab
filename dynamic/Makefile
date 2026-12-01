CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: dynamic

dynamic: src/dynamic.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: dynamic
	./dynamic

clean:
	rm -f dynamic
