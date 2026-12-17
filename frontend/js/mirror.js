/**
 * Path mirroring utilities - makes the other alliance's version of a path.
 *
 * The BIOBUZZ field is the same when rotated 180 degrees, so "mirroring" is a half turn
 * about the field center (the origin), not a reflection:
 *   x  -> -x
 *   y  -> -y
 *   heading -> heading - pi  (same angle as heading + pi)
 *   vx -> -vx,  vy -> -vy,  omega -> omega
 *   drive, strafe, turn (robot frame) -> unchanged
 */

/**
 * Rotate a single waypoint object 180 degrees about the origin.
 */
export function mirrorWaypoint(wp) {
    const m = { ...wp };
    m.x = -wp.x;
    m.y = -wp.y;
    m.heading = wp.heading - Math.PI;

    if (wp.type === 'intake') {
        m.intake_x = -wp.intake_x;
        m.intake_y = -wp.intake_y;
    }

    // Drop expression fields – the mirrored file uses concrete values only
    const expFields = [
        'x_exp', 'y_exp', 'heading_exp', 'v_max_exp', 'omega_max_exp',
        'intake_x_exp', 'intake_y_exp', 'intake_distance_exp',
        'intake_velocity_max_exp', 'intake_velocity_slack_exp'
    ];
    expFields.forEach(f => delete m[f]);

    return m;
}

/**
 * Rotate a single constraint object 180 degrees about the origin.
 */
export function mirrorConstraint(con) {
    const m = { ...con, params: { ...con.params } };

    // Drop expression fields
    delete m.params_exp;

    switch (con.type) {
        case 'circle-obstacle':
            m.params.cx = -con.params.cx;
            m.params.cy = -con.params.cy;
            break;
        case 'stay-in-rect':
            // Rectangle defined by bottom-left (x, y) + width/height.
            // The old top-right corner becomes the new bottom-left.
            m.params.x = -(con.params.x + con.params.width);
            m.params.y = -(con.params.y + con.params.height);
            break;
        // stay-in-lane, heading-tangent, max-velocity, max-omega
        // depend on waypoint indices (already rotated) or scalar limits – no change needed.
    }

    return m;
}

/**
 * Rotate solved trajectory data 180 degrees about the origin.
 *
 * State vector: [vx, vy, omega, px, py, theta]
 * Control vector: [drive, strafe, turn], in the robot frame so it doesn't change
 */
export function mirrorTrajectoryResult(trajectory) {
    if (!trajectory) return null;

    return {
        ...trajectory,
        states: trajectory.states.map(s => [
            -s[0],             // vx  -> -vx
            -s[1],             // vy  -> -vy
             s[2],             // omega -> omega
            -s[3],             // px  -> -px
            -s[4],             // py  -> -py
             s[5] - Math.PI    // theta -> theta - pi
        ]),
        controls: trajectory.controls.map(c => [...c])
    };
}

/**
 * Rotate an entire serialized project 180 degrees about the origin.
 *
 * Takes the output of serializeProject() and returns a deep-cloned,
 * fully mirrored version suitable for saving as a standalone project file.
 */
export function mirrorProjectData(projectData) {
    const mirrored = JSON.parse(JSON.stringify(projectData)); // deep clone

    mirrored.trajectories = mirrored.trajectories.map(traj => {
        // Mirror waypoints
        traj.waypoints = traj.waypoints.map(wp => mirrorWaypoint(wp));

        // Mirror constraints
        traj.constraints = (traj.constraints || []).map(con => mirrorConstraint(con));

        // Mirror solved trajectory
        if (traj.trajectory) {
            traj.trajectory = mirrorTrajectoryResult(traj.trajectory);
        }

        return traj;
    });

    return mirrored;
}
