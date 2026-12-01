
/* dynamic: obstacles that move between bakes. */
#include <stdio.h>

/* does a moving obstacle's swept box touch a cell */
static int swept_hits(double ox0, double oy0, double ox1, double oy1,
                      double cx, double cy, double half) {
    double x0 = ox0 < ox1 ? ox0 : ox1, x1 = ox0 < ox1 ? ox1 : ox0;
    double y0 = oy0 < oy1 ? oy0 : oy1, y1 = oy0 < oy1 ? oy1 : oy0;
    if (x1 < cx - half || x0 > cx + half) return 0;
    if (y1 < cy - half || y0 > cy + half) return 0;
    return 1;
}

/* carving a cell costs one rebuild; the alternative is local avoidance */
static int carve_cost(int cells) { return cells <= 0 ? -1 : cells; }

/* rebuild is cheaper once the number of blocked cells exceeds a share of the graph */
static int prefer_rebuild(int blocked, int total) {
    if (blocked < 0 || total <= 0) return -1;
    return blocked * 4 >= total;
}

static int failures = 0;
static void check(const char* n,int ok){printf("%s=%d\n",n,ok?1:0);if(!ok)failures++;}

int main(void) {
    check("hit", swept_hits(0,0,10,10, 5,5, 1.0) == 1);
    check("miss", swept_hits(0,0,1,1, 100,100, 1.0) == 0);
    check("edge", swept_hits(0,0,10,0, 10,0, 0.5) == 1);
    check("corner_miss", swept_hits(0,0,1,1, 3,3, 0.5) == 0);

    check("carve", carve_cost(5) == 5);
    check("carve_bad", carve_cost(0) == -1);

    check("small_block_rebuild", prefer_rebuild(30, 100) == 1);
    check("tiny_block_rebuild", prefer_rebuild(10, 100) == 0);
    check("half", prefer_rebuild(25, 100) == 1);
    check("bad", prefer_rebuild(-1, 100) == -1);

    printf("all_ok=%d\n", failures==0);
    return failures==0?0:1;
}
