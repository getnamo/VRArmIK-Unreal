# VRArmIK-Unreal

Shoulders and elbows from a headset and two hands, for Unreal Engine. An implementation of
[Human Upper-Body Inverse Kinematics for Increased Embodiment in Consumer-Grade Virtual Reality](https://www.markussteinberger.net/papers/HumanUpperBodyIK.pdf)
(Parger et al., VRST 2018), whose authors released a [Unity version](https://github.com/dabeschte/VRArmIK)
([video](https://www.youtube.com/watch?v=dHgH6Xsi3JQ)).

## Using it

1. Add a **VRArmIK** component to the pawn.
2. Every frame, call `UpdateInput` with the tracking origin's transform and the hands' and head's transforms *relative to that origin* (a motion controller's and the camera's relative transform, if they are attached to it).
3. Bind `OnIKUpdated`, or call `PollLatestData`. `Neck`, `Left`/`Right` `.Shoulder` and `.Elbow` are relative to the origin too.
4. Once per player, have them stand in a T-pose with palms down and call `CalibrateAtTPose`. It measures height, arm span and how the controllers sit in the hands, and saves them to `Saved/VRArmIKCalibration.json`. `SetCalibration` sets a known size instead.

Joint rotations are relative to that T-pose, where every joint has the body's rotation. To drive a skeleton, set each bone to `Rotation * (the bone's rotation in the T-pose)`, and share `ForearmTwist` over the forearm's twist bones.

Needs the SocketIOClient plugin, for its JSON conversion.

## Constants

`Settings` on the component has every constant, with a description.

Equation 4 as printed stays at its 175° limit for nearly every pose in front of the body, so the elbow always points straight down. The defaults are refitted the way the paper describes, by error minimization on arm poses (mocap, scored on clips left out of the fit). `PaperSettings` returns the printed constants and `ReleasedSettings` the elbow function of the authors' Unity code.

A few settings marked "not in the paper" keep the result steady: the chest remembers which way it faces when the hands are ambiguous, the wrist's influence is capped, and both are lightly smoothed.

## Tests

`Automation RunTests VRArmIK` replays recorded poses and checks calibration with tilted controllers. The recordings (`Resources/Tests/arm_poses.csv`) come from the interactive testbed the solver was worked out in, in the SpacerVR repository under `Resources/VRArmIK/testbed`.
