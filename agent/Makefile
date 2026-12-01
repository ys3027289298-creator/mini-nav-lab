CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: agent

agent: src/agent.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: agent
	./agent

clean:
	rm -f agent
