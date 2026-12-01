CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: link

link: src/link.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: link
	./link

clean:
	rm -f link
