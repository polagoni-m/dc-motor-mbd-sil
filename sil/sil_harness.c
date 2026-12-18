/*
 * sil_harness.c - host-PC software-in-the-loop harness for the Embedded Coder
 * generated MotorCtrl code.
 *
 * Reads the controller input vectors recorded during MIL (one row per 1 ms
 * step), drives MotorCtrl_step() once per row through the generated root I/O
 * structures, and writes the outputs in the same CSV layout as the MIL
 * reference so they can be compared back-to-back.
 *
 * usage: sil_harness <inputs.csv> <outputs.csv>
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "MotorCtrl.h"

#define LINE_MAX_LEN 512

int main(int argc, char **argv)
{
    if (argc != 3) {
        fprintf(stderr, "usage: %s <inputs.csv> <outputs.csv>\n", argv[0]);
        return 2;
    }
    FILE *fin = fopen(argv[1], "r");
    FILE *fout = fopen(argv[2], "w");
    if (fin == NULL || fout == NULL) {
        fprintf(stderr, "cannot open files\n");
        return 2;
    }

    char line[LINE_MAX_LEN];
    if (fgets(line, sizeof line, fin) == NULL) { /* header */
        fprintf(stderr, "empty input\n");
        return 2;
    }
    fprintf(fout, "k,v_cmd,mode,fault_code,vel_est\n");

    MotorCtrl_initialize();
    long n = 0;
    while (fgets(line, sizeof line, fin) != NULL) {
        long k;
        float pos_cmd, pos_meas, i_meas, vbus, temp_meas;
        int enable_req, reset_req;
        if (sscanf(line, "%ld,%f,%f,%f,%f,%f,%d,%d", &k, &pos_cmd, &pos_meas, &i_meas,
                   &vbus, &temp_meas, &enable_req, &reset_req) != 8) {
            fprintf(stderr, "parse error at row %ld\n", n);
            return 3;
        }
        MotorCtrl_U.pos_cmd = pos_cmd;
        MotorCtrl_U.pos_meas = pos_meas;
        MotorCtrl_U.i_meas = i_meas;
        MotorCtrl_U.vbus = vbus;
        MotorCtrl_U.temp_meas = temp_meas;
        MotorCtrl_U.enable_req = (enable_req != 0);
        MotorCtrl_U.reset_req = (reset_req != 0);

        MotorCtrl_step();

        fprintf(fout, "%ld,%.9g,%u,%u,%.9g\n", k, (double)MotorCtrl_Y.v_cmd,
                (unsigned)MotorCtrl_Y.mode, (unsigned)MotorCtrl_Y.fault_code,
                (double)MotorCtrl_Y.vel_est);
        n++;
    }
    fclose(fin);
    fclose(fout);
    printf("%s: %ld steps\n", argv[1], n);
    return 0;
}
