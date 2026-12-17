
/* SafePath Day 2 - Virtual 2D LiDAR */

(function () {
    "use strict";

    const SP = window.SP = window.SP || {};

    const toRad = degrees =>
        degrees * Math.PI / 180;

    function raySegmentDistance(origin, direction, a, b) {

        const sx = b[0] - a[0];
        const sy = b[1] - a[1];

        const denominator =
            direction.x * sy -
            direction.y * sx;

        if (Math.abs(denominator) < 1e-10) {
            return null;
        }

        const ax = a[0] - origin.x;
        const ay = a[1] - origin.y;

        const t =
            (ax * sy - ay * sx) / denominator;

        const u =
            (ax * direction.y - ay * direction.x) /
            denominator;

        if (t >= 0 && u >= 0 && u <= 1) {
            return t;
        }

        return null;
    }

    class VirtualLidar {

        constructor(fixture) {
            this.fixture = fixture;
            this.config = fixture.lidar;
        }

        scan(pose, timestamp_ms, angles) {

            angles = angles ||
                this.config.beamAngles_deg;

            const mount =
                this.config.mountingOffset_m;

            const ch = Math.cos(pose.heading_rad);
            const sh = Math.sin(pose.heading_rad);

            /* Calculate LiDAR mounting position */

            const origin = {

                x: pose.x +
                    ch * mount.x -
                    sh * mount.y,

                y: pose.y +
                    sh * mount.x +
                    ch * mount.y
            };

            const mountYaw =
                toRad(mount.yaw_deg || 0);

            const results = [];

            for (const angleDeg of angles) {

                const worldAngle =
                    pose.heading_rad +
                    mountYaw +
                    toRad(angleDeg);

                const direction = {

                    x: Math.cos(worldAngle),

                    y: Math.sin(worldAngle)
                };

                let nearest = Infinity;

                /* Check all walls */

                for (const wall of this.fixture.walls) {

                    const distance =
                        raySegmentDistance(
                            origin,
                            direction,
                            wall.a,
                            wall.b
                        );

                    if (distance !== null &&
                        distance < nearest) {

                        nearest = distance;
                    }
                }

                const valid =
                    Number.isFinite(nearest) &&
                    nearest >= this.config.minRange_m &&
                    nearest <= this.config.maxRange_m;

                results.push({

                    timestamp_ms,

                    angle_deg: angleDeg,

                    range_m: valid
                        ? Number(nearest.toFixed(5))
                        : null,

                    valid,

                    frame: "SIMULATED"
                });
            }

            return results;
        }
    }

    SP.VirtualLidar = VirtualLidar;

})();
