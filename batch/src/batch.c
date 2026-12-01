
/* batch: amortise repeated neighbour queries over a frame. */
#include <stdio.h>

/* a naive query scans everything; a grid narrows it to the local cell */
static int naive_ops(int n) { return n <= 0 ? -1 : n; }

static int grid_ops(int n, int cells) {
    if (n <= 0 || cells <= 0) return -1;
    return (n + cells - 1) / cells;
}

/* break-even point between rebuilding a grid and scanning plainly */
static int break_even(int n, int cells) {
    if (n <= 0 || cells <= 0) return -1;
    int build = cells;
    int saved_per_query = naive_ops(n) - grid_ops(n, cells);
    if (saved_per_query <= 0) return -1;
    return (build + saved_per_query - 1) / saved_per_query;
}

static int failures = 0;
static void check(const char* n,int ok){printf("%s=%d\n",n,ok?1:0);if(!ok)failures++;}

int main(void) {
    check("naive", naive_ops(100) == 100);
    check("grid", grid_ops(100, 10) == 10);
    check("grid_ceil", grid_ops(105, 10) == 11);
    check("bad", naive_ops(0) == -1);

    int be = break_even(100, 10);
    check("be_pos", be > 0 && be < 10);
    check("be_bad", break_even(0, 10) == -1);
    check("be_no_gain", break_even(10, 1) == -1);   /* one cell saves nothing */

    printf("all_ok=%d\n", failures==0);
    return failures==0?0:1;
}
