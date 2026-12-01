
/* agent: separation between agents sharing a corridor. */
#include <stdio.h>
#include <math.h>

static double dist2(double ax, double ay, double bx, double by) {
    double dx = ax-bx, dy = ay-by;
    return dx*dx + dy*dy;
}

/* repulsion strength falls with distance and vanishes past the radius */
static double repulse(double d, double radius, double k) {
    if (radius <= 0.0 || k < 0.0 || d < 0.0) return -1.0;
    if (d >= radius) return 0.0;
    return k * (radius - d) / radius;
}

/* number of neighbours inside the radius */
static int neighbours(const double* xs, const double* ys, int n, int me, double r) {
    if (!xs || !ys || n <= 0 || me < 0 || me >= n || r <= 0.0) return -1;
    int c = 0;
    for (int i = 0; i < n; i++) {
        if (i == me) continue;
        if (dist2(xs[me], ys[me], xs[i], ys[i]) < r*r) c++;
    }
    return c;
}

/* a corridor of width w fits at most floor(w / d) agents abreast */
static int corridor_capacity(double w, double d) {
    if (w <= 0.0 || d <= 0.0) return -1;
    return (int)(w / d);
}

static int failures = 0;
static void check(const char* n,int ok){printf("%s=%d\n",n,ok?1:0);if(!ok)failures++;}

int main(void) {
    check("d2", fabs(dist2(0,0,3,4) - 25.0) < 1e-9);
    check("near", repulse(0.5, 1.0, 2.0) > 0.9);
    check("far", repulse(2.0, 1.0, 2.0) == 0.0);
    check("zero_d", repulse(0.0, 1.0, 2.0) == 2.0);
    check("bad", repulse(1.0, 0.0, 1.0) < 0.0);

    double xs[3] = {0, 0.5, 10}, ys[3] = {0, 0, 10};
    check("n1", neighbours(xs, ys, 3, 0, 1.0) == 1);
    check("n0", neighbours(xs, ys, 3, 2, 1.0) == 0);
    check("nb_bad", neighbours(xs, ys, 3, 5, 1.0) == -1);

    check("cap", corridor_capacity(4.0, 1.0) == 4);
    check("cap_frac", corridor_capacity(4.5, 1.0) == 4);
    check("cap_bad", corridor_capacity(0.0, 1.0) == -1);

    printf("all_ok=%d\n", failures==0);
    return failures==0?0:1;
}
