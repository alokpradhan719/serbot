
/* SafePath Day 2 - Simulation Configuration */

(function () {
    "use strict";

    const SP = window.SP = window.SP || {};

    const DEFAULTS = Object.freeze({
        distanceUnit: "metres",
        timeUnit: "milliseconds",
        angleUnit: "radians internally",
        worldAxes: "x east, y north, z up",
        robotAxes: "x forward, y left, z up",
        gravity: 9.80665
    });

    async function loadFixture(
        url = "fixtures/two_corridor.json"
    ) {
        const response = await fetch(url, {
            cache: "no-store"
        });

        if (!response.ok) {
            throw new Error(
                "Could not load simulation fixture: " +
                response.status
            );
        }

        const fixture = await response.json();

        validateFixture(fixture);

        return fixture;
    }

    function validateFixture(fixture) {

        if (!fixture) {
            throw new Error("Fixture is missing.");
        }

        if (!Array.isArray(fixture.walls)) {
            throw new Error("Walls must be an array.");
        }

        if (!fixture.robot ||
            !fixture.robot.startPose ||
            !fixture.robot.goal) {
            throw new Error("Robot start or goal is missing.");
        }

        if (!fixture.lidar || !fixture.imu) {
            throw new Error("Sensor configuration is missing.");
        }

        if (!fixture.simulation ||
            fixture.simulation.fixedTimeStep_ms <= 0) {
            throw new Error("Invalid simulation time step.");
        }

        if (fixture.lidar.maxRange_m <=
            fixture.lidar.minRange_m) {
            throw new Error("Invalid LiDAR range.");
        }

        if (!Array.isArray(
            fixture.lidar.beamAngles_deg
        )) {
            throw new Error("LiDAR beam angles are missing.");
        }

        for (const wall of fixture.walls) {
            if (!wall.a || !wall.b ||
                wall.a.length !== 2 ||
                wall.b.length !== 2) {
                throw new Error(
                    "Invalid wall definition: " + wall.id
                );
            }
        }

        return true;
    }

    SP.SimulationConfig = {
        DEFAULTS,
        loadFixture,
        validateFixture
    };

})();
