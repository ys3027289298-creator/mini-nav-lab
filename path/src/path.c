
/* path: funnel smoothing and corner cutting limits. */
#include <stdio.h>
#include <math.h>

typedef struct { double x, y; } P;

static double cross(P a, P b, P c) {
    return (b.x-a.x)*(c.y-a.y) - (b.y-a.y)*(c.x-a.x);
}

/* a corner may be cut only if the deviation stays under the radius */
static int may_cut(P prev, P corner, P next, double radius) {
    if (radius <= 0.0) return -1;
    double len1 = hypot(corner.x-prev.x, corner.y-prev.y);
    double len2 = hypot(next.x-corner.x, next.y-corner.y);
    if (len1 < 1e-9 || len2 < 1e-9) return 0;
    double area = fabs(cross(prev, corner, next));
    double base = hypot(next.x-prev.x, next.y-prev.y);
    if (base < 1e-9) return 0;
    double height = area / base;
    return height <= radius;
}

/* smoothing reduces node count; report how many survive */
static int smooth(P* pts, int n, double radius) {
    if (!pts || n <= 2 || radius <= 0.0) return -1;
    int keep = 1;
    for (int i = 1; i + 1 < n; i++)
        if (!may_cut(pts[i-1], pts[i], pts[i+1], radius)) keep++;
    keep++;
    return keep;
}

static int failures = 0;
static void check(const char* n,int ok){printf("%s=%d\n",n,ok?1:0);if(!ok)failures++;}

int main(void) {
    check("cross_pos", cross((P){0,0}, (P){1,0}, (P){1,1}) > 0.0);
    check("cross_zero", fabs(cross((P){0,0}, (P){1,0}, (P){2,0})) < 1e-9);

    check("sharp_cut", may_cut((P){0,0}, (P){10,0}, (P){10,10}, 1.0) == 0);
    check("flat_ok", may_cut((P){0,0}, (P){1,0}, (P){2,0}, 1.0) == 1);
    check("bad_r", may_cut((P){0,0}, (P){1,0}, (P){2,0}, 0.0) == -1);

    P pts[4] = {{0,0},{1,0},{2,0},{3,0}};
    check("collinear_all_kept", smooth(pts, 4, 1.0) == 2);
    P zig[4] = {{0,0},{10,0},{10,10},{20,10}};
    check("zig_kept", smooth(zig, 4, 1.0) == 4);
    check("smooth_bad", smooth(pts, 1, 1.0) == -1);

    printf("all_ok=%d\n", failures==0);
    return failures==0?0:1;
}
