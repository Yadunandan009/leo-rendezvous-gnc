"""Save one closed-loop flight as a Vizard playback file, STATUS item 10.

Flies the scenario as usual, then hands the truth trajectory to Basilisk's viewer interface.
Basilisk does no dynamics here. Attitude is not simulated in this project: both spacecraft are
drawn aligned with the target's rotating frame, only so that the approach cone points the right way.

    python scripts/vizard_export.py --seed 1000
"""
import argparse
from pathlib import Path

import numpy as np
from Basilisk.architecture import messaging
from Basilisk.simulation import spacecraft
from Basilisk.utilities import SimulationBaseClass, macros, simIncludeGravBody, vizSupport

from rendezvous.closed_loop import fly
from rendezvous.config import load_scenario, mean_motion, target_radius
from rendezvous.truth import circular_target, relative_to_inertial

OUT = Path(__file__).resolve().parents[1] / "outputs"
NAMES = ("target", "chaser")


def inertial_states(cfg, flight):
    """Target and chaser inertial states, and the target-frame angle, at every flight time."""
    mu, radius, n = cfg["constants"]["mu_m3_s2"], target_radius(cfg), mean_motion(cfg)
    start = circular_target(mu, radius)
    for t, rel in zip(flight.times, flight.truth):
        c, s = np.cos(n * t), np.sin(n * t)
        turn = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        target = np.concatenate((turn @ start[:3], turn @ start[3:]))
        yield target, relative_to_inertial(target, rel), np.arctan2(s, c)


def export(cfg, flight, path):
    step = macros.sec2nano(float(flight.times[1] - flight.times[0]))
    sim = SimulationBaseClass.SimBaseClass()
    sim.CreateNewProcess("process").addTask(sim.CreateNewTask("task", step))

    # Stand-ins that give the viewer two names. Their states are overridden below.
    craft = [spacecraft.Spacecraft() for _ in NAMES]
    for body, name in zip(craft, NAMES):
        body.ModelTag = name
    gravity = simIncludeGravBody.gravBodyFactory()
    gravity.createEarth().isCentralBody = True
    gravity.addBodiesTo(craft[0])

    viz = vizSupport.enableUnityVisualization(sim, "task", craft, saveFile=str(path))
    messages = [messaging.SCStatesMsg() for _ in NAMES]
    # Index, do not iterate: iterating scData returns copies and the subscription is lost.
    for i, message in enumerate(messages):
        viz.scData[i].scStateInMsg.subscribeTo(message)

    viz.settings.showSpacecraftLabels = 1
    viz.settings.mainCameraTarget = "target"
    # Stay in the 1:1 close-up view out to 10 km. Beyond the default switch point Vizard changes
    # to planet view, which enlarges the spacecraft and shrinks the whole approach to a pixel.
    viz.settings.forceStartAtSpacecraftLocalView = 1
    viz.settings.scViewToPlanetViewBoundaryMultiplier = 10  # x 1000 m
    viz.settings.trueTrajectoryLinesOn = 2  # path relative to the chief ...
    viz.settings.relativeOrbitFrame = 1     # ... drawn in its rotating (Hill) frame
    # The chief is the camera target. Do not set liveSettings.relativeOrbitChief: Vizard 2.4
    # applies it before the chief menu exists, throws, and playback never starts.
    vizSupport.createConeInOut(
        viz, fromBodyName="target", toBodyName="chaser", coneColor="green", isKeepIn=True,
        normalVector_B=[0.0, -1.0, 0.0],  # behind the target, down V-bar
        incidenceAngle=np.radians(flight.half_angle_deg),
        coneHeight=float(np.linalg.norm(flight.truth[0, :3])))

    n = mean_motion(cfg)
    for k, (target, chaser, angle) in enumerate(inertial_states(cfg, flight)):
        for state, message in zip((target, chaser), messages):
            payload = messaging.SCStatesMsgPayload()
            payload.r_BN_N, payload.r_CN_N = state[:3].tolist(), state[:3].tolist()
            payload.v_BN_N, payload.v_CN_N = state[3:].tolist(), state[3:].tolist()
            payload.sigma_BN = [0.0, 0.0, float(np.tan(angle / 4))]
            payload.omega_BN_B = [0.0, 0.0, n]
            message.write(payload, k * step)
        if k == 0:
            sim.InitializeSimulation()
        sim.ConfigureStopTime(k * step)
        sim.ExecuteSimulation()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seed", type=int, default=1000)
    parser.add_argument("--no-thrust-errors", action="store_true")
    args = parser.parse_args()

    cfg = load_scenario()
    flight = fly(cfg, args.seed, thrust_errors=not args.no_thrust_errors)
    OUT.mkdir(exist_ok=True)
    path = OUT / f"vizard_seed{args.seed}.bin"
    export(cfg, flight, path)
    print(f"miss {flight.end_miss:.3f} m, delta-v {flight.delta_v:.2f} m/s")
    print(f"open this in Vizard: {path}")


if __name__ == "__main__":
    main()
