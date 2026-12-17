
/* SafePath Day 2 - Fixed Step Robot Model */

(function () {
    "use strict";

    const SP = window.SP = window.SP || {};

    function wrapAngle(angle) {
        return Math.atan2(
            Math.sin(angle),
            Math.cos(angle)
        );
    }

    class FixedStepRobot {

        constructor(fixture) {

            this.fixture = fixture;

            this.dt =
                fixture.simulation.fixedTimeStep_ms / 1000;

            this.reset();
        }

        reset() {

            const start = this.fixture.robot.startPose;

            const heading =
                start.heading_deg * Math.PI / 180;

            this.groundTruth = {
                x: start.x,
                y: start.y,
                heading_rad: heading
            };

            this.estimated = {
                x: start.x,
                y: start.y,
                heading_rad: heading
            };

            this.command = {
                linear_mps: 0,
                angular_rps: 0
            };

            this.timestamp_ms = 0;

            this.previousVelocity = 0;

            this.lastImu = null;

            return this.snapshot();
        }

        setCommand(command = {}) {

            const linear =
                Number(command.linear_mps ?? 0);

            const angular =
                Number(command.angular_rps ?? 0);

            if (!Number.isFinite(linear) ||
                !Number.isFinite(angular)) {
                throw new Error(
                    "Invalid robot movement command."
                );
            }

            this.command = {
                linear_mps: linear,
                angular_rps: angular
            };
        }

        step() {

            const dt = this.dt;

            const v = this.command.linear_mps;
            const w = this.command.angular_rps;

            const oldHeading =
                this.groundTruth.heading_rad;

            /* Ground-truth movement */

            if (Math.abs(w) < 1e-9) {

                this.groundTruth.x +=
                    v * dt * Math.cos(oldHeading);

                this.groundTruth.y +=
                    v * dt * Math.sin(oldHeading);

            } else {

                const nextHeading = oldHeading + w * dt;

                this.groundTruth.x +=
                    (v / w) *
                    (
                        Math.sin(nextHeading) -
                        Math.sin(oldHeading)
                    );

                this.groundTruth.y -=
                    (v / w) *
                    (
                        Math.cos(nextHeading) -
                        Math.cos(oldHeading)
                    );
            }

            this.groundTruth.heading_rad =
                wrapAngle(oldHeading + w * dt);

            /* Simulated IMU values */

            const acceleration =
                (v - this.previousVelocity) / dt;

            const bias =
                this.fixture.imu.gyroBias_rps;

            const imu = {

                timestamp_ms:
                    this.timestamp_ms +
                    this.fixture.simulation.fixedTimeStep_ms,

                gx: bias.x,

                gy: bias.y,

                gz: w + bias.z,

                ax: acceleration,

                ay: 0,

                az: SP.SimulationConfig.DEFAULTS.gravity
            };

            /* Estimated movement */

            this.estimated.x +=
                v * dt *
                Math.cos(this.estimated.heading_rad);

            this.estimated.y +=
                v * dt *
                Math.sin(this.estimated.heading_rad);

            this.estimated.heading_rad =
                wrapAngle(
                    this.estimated.heading_rad +
                    (imu.gz - bias.z) * dt
                );

            this.previousVelocity = v;

            this.timestamp_ms = imu.timestamp_ms;

            this.lastImu = imu;

            return {
                timestamp_ms: this.timestamp_ms,
                imu,
                pose: this.snapshot()
            };
        }

        runFor(duration_ms) {

            if (duration_ms < 0) {
                throw new Error(
                    "Duration cannot be negative."
                );
            }

            const count = Math.round(
                duration_ms / (this.dt * 1000)
            );

            const samples = [];

            for (let i = 0; i < count; i++) {
                samples.push(this.step());
            }

            return samples;
        }

        snapshot() {

            return {
                timestamp_ms: this.timestamp_ms,

                groundTruth: {
                    ...this.groundTruth
                },

                estimated: {
                    ...this.estimated
                },

                command: {
                    ...this.command
                }
            };
        }

        poseError() {

            const dx =
                this.estimated.x -
                this.groundTruth.x;

            const dy =
                this.estimated.y -
                this.groundTruth.y;

            return {
                position_error_m:
                    Math.hypot(dx, dy),

                heading_error_rad:
                    wrapAngle(
                        this.estimated.heading_rad -
                        this.groundTruth.heading_rad
                    )
            };
        }
    }

    SP.FixedStepRobot = FixedStepRobot;

})();
