
/* link: jump links with a success estimate and a cost. */
#include <stdio.h>
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif


/* ballistic range for a takeoff speed at an angle */
static double jump_range(double v, double angle_deg, double g) {
    if (v <= 0.0 || g <= 0.0 || angle_deg <= 0.0 || angle_deg >= 90.0) return -1.0;
    double a = angle_deg * M_PI / 180.0;
    return v*v * sin(2.0*a) / g;
}

/* success chance falls once the gap approaches the range */
static double success(double gap, double range) {
    if (gap < 0.0 || range <= 0.0) return -1.0;
    if (gap <= range) return 1.0;
    return range / gap;
}

/* a link is worth adding only if it shortens the route by more than its risk */
static int worth_it(double shortcut, double length, double p, double fail_penalty) {
    if (length <= 0.0 || p < 0.0 || p > 1.0 || fail_penalty < 0.0) return -1;
    double expect = p * shortcut + (1.0 - p) * fail_penalty;
    return expect < length;
}

static int failures = 0;
static void check(const char* n,int ok){printf("%s=%d\n",n,ok?1:0);if(!ok)failures++;}

int main(void) {
    check("range", fabs(jump_range(10.0, 45.0, 9.8) - 10.0) < 0.5);
    check("short_angle", jump_range(10.0, 30.0, 9.8) < jump_range(10.0, 45.0, 9.8));
    check("range_bad", jump_range(0.0, 45.0, 9.8) < 0.0);
    check("bad_angle", jump_range(10.0, 90.0, 9.8) < 0.0);

    check("sure", success(5.0, 10.0) == 1.0);
    check("risky", fabs(success(20.0, 10.0) - 0.5) < 1e-9);
    check("succ_bad", success(-1.0, 10.0) < 0.0);

    check("shortcut", worth_it(5.0, 20.0, 1.0, 50.0) == 1);
    check("risky_no", worth_it(5.0, 20.0, 0.1, 200.0) == 0);
    check("bad_p", worth_it(5.0, 20.0, 2.0, 1.0) == -1);

    printf("all_ok=%d\n", failures==0);
    return failures==0?0:1;
}
