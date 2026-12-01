/*
 * Measured dimensions of this robot, shared by the firmware and the
 * simulation so that a re-measurement changes both.
 */
#ifndef TB_ROBOT_H
#define TB_ROBOT_H

#define TB_WHEEL_RADIUS 0.0325        /* m, measured: 65 mm diameter */
/* 5 hand turns of the right wheel gave 2881 edges (2026-11-23); a 50 cm push
 * along a tape agrees. Logs recorded before then used 890: their wheel angles
 * and speeds are 890 / 576 = 1.545 times too low (see data/README.md). */
#define TB_ENCODER_EDGES_PER_REV 576.0

#endif
