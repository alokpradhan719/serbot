
/* SafePath Day 2 - Virtual MPU6050 */

(function () {
    "use strict";

    const SP = window.SP = window.SP || {};

    class VirtualMPU6050 {

        constructor(fixture) {

            this.fixture = fixture;

            this.lastSample = null;
        }

        sample(modelStep) {

            if (!modelStep || !modelStep.imu) {

                throw new Error(
                    "Robot model IMU sample is missing."
                );
            }

            const s = modelStep.imu;

            this.lastSample = {

                timestamp_ms: s.timestamp_ms,

                gx: s.gx,
                gy: s.gy,
                gz: s.gz,

                ax: s.ax,
                ay: s.ay,
                az: s.az,

                gyro_unit: "rad/s",

                accel_unit: "m/s^2",

                frame: "SIMULATED"
            };

            return {
                ...this.lastSample
            };
        }

        reset() {
            this.lastSample = null;
        }
    }

    SP.VirtualMPU6050 = VirtualMPU6050;

})();
