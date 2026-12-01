
/* cover: pick cover points that see an enemy but stay hidden. */
#include <stdio.h>

typedef struct { double x, y; } P;

static double dist(P a, P b) {
    double dx = a.x-b.x, dy = a.y-b.y;
    return dx*dx + dy*dy;
}

/* a point is valid cover when it is close enough to shoot and blocked from view */
static int is_cover(P p, P enemy, double range, int blocked) {
    if (range <= 0.0) return -1;
    if (dist(p, enemy) > range*range) return 0;
    return blocked ? 1 : 0;
}

/* score favours short exposure: distance to the nearest corner */
static double score(P p, P corner, double weight) {
    if (weight < 0.0) return -1.0;
    return weight / (1.0 + dist(p, corner));
}

static int best_cover(const P* cand, int n, P enemy, double range,
                      const int* blocked, P corner, double weight, int* idx) {
    if (!cand || !blocked || !idx || n <= 0) return -1;
    double best = -1.0; *idx = -1;
    for (int i = 0; i < n; i++) {
        if (!is_cover(cand[i], enemy, range, blocked[i])) continue;
        double s = score(cand[i], corner, weight);
        if (s > best) { best = s; *idx = i; }
    }
    return *idx >= 0 ? 0 : 1;
}

static int failures = 0;
static void check(const char* n,int ok){printf("%s=%d\n",n,ok?1:0);if(!ok)failures++;}

int main(void) {
    P e = {0,0};
    check("in_range", dist((P){1,0}, e) == 1.0);
    check("cover_ok", is_cover((P){1,0}, e, 2.0, 1) == 1);
    check("exposed", is_cover((P){1,0}, e, 2.0, 0) == 0);
    check("too_far", is_cover((P){10,0}, e, 2.0, 1) == 0);
    check("bad_range", is_cover((P){1,0}, e, 0.0, 1) == -1);

    check("score_near", score((P){0.1,0}, (P){0,0}, 1.0) > score((P){5,0}, (P){0,0}, 1.0));

    P cand[3] = {{1,0},{5,0},{0.5,0}};
    int blocked[3] = {1,1,0};
    int idx = -1;
    check("best", best_cover(cand, 3, e, 10.0, blocked, (P){0,0}, 1.0, &idx) == 0);
    check("best_idx", idx == 0);
    int nb[3] = {0,0,0};
    check("none", best_cover(cand, 3, e, 10.0, nb, (P){0,0}, 1.0, &idx) == 1);
    check("bad", best_cover(NULL, 3, e, 10.0, blocked, (P){0,0}, 1.0, &idx) == -1);

    printf("all_ok=%d\n", failures==0);
    return failures==0?0:1;
}
