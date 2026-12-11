# Why a Go2 Pro can rise unevenly after a cold boot

An intermittent fault appeared before anyone tried to walk the robot. The Go2 began its stock stand sequence, but the legs did not rise symmetrically. Motor packets kept arriving at roughly 500 Hz, error and loss fields read zero, and the recorded bus voltage was 28.3–30.2 V. Those checks established that the actuators were communicating. They could not establish where each joint actually was.

## What angle does the encoder know at power-on?

The project’s inspection of `basic_service` identified a single-turn rotor measurement and a startup routine called `Sectorcorrection`. A gearbox lets the rotor complete several turns while the output joint turns once. If the reduction is `G`, joint angles separated by `T = 2π/G` give the encoder the same rotor phase. On the first valid motor packet, the routine selects the sector closest to a stored folded reference, `RefQ`. The selected sector persists for that boot. The feedback and command paths use the same selection. [Original release investigation](https://github.com/AstroKido/go2_ps_controller/blob/78fb4e763ba53fbb90523d6950494ba73ea02240/README.md#1-go2-pro-startup-anomaly-investigation)

| Joint | Reduction found in initialization | One rotor turn at the joint | Nearest-sector boundary from reference |
| --- | ---: | ---: | ---: |
| Hip or thigh | 6.333 | 56.85° | ±28.42° |
| Calf | 12.13825 | 29.66° | ±14.83° |

For a calf, the reference is −2.8117 rad. On the opening side, the midpoint between candidate sectors is about −2.553 rad. A small physical change across that midpoint can change the selected joint coordinate by an entire 0.518 rad. This is a calculated ambiguity boundary for the inspected initialization logic. It is not a measured trip angle.

## What changed between boots?

The recorded pre-stand window showed at most 0.00021 rad of joint movement over 15–19 s. In the available command captures, the stock controller then applied a two-stage stand ramp with position gain 80 and damping gain 1. The service log advanced from `STANDING` to `STAND` in 1.340 s. A state transition on schedule is weak evidence of physical convergence when the position feedback itself may carry an offset.

The starting posture changed how much room a joint had before the calculated boundary. In damping, observed calf angles ranged from about −2.53 to −2.31 rad. In powered StandDown, they clustered around −2.65 rad, leaving about 5.4° on the opening side. StandDown describes the powered posture. Weight can still shift a leg after shutdown.

| Controlled tight-fold boot | Largest initial deviation from folded reference, as a fraction of T | Roll / pitch at STAND | STANDING → STAND |
| --- | ---: | ---: | ---: |
| 1 | 0.091 | +0.67° / −3.29° | 1.340 s |
| 2 | 0.076 | +0.80° / −3.84° | 1.340 s |
| 3 | 0.071 | +0.52° / −3.89° | 1.340 s |

All three boots ended normally. Initial calf readings ranged from −2.851 to −2.822 rad, and each run recorded zero motor and sport errors. The [release trial table](https://github.com/AstroKido/go2_ps_controller/blob/78fb4e763ba53fbb90523d6950494ba73ea02240/README.md#experimentally-verified-mitigation-33-controlled-cold-boots) preserves the per-leg values. Early userspace telemetry begins after the network comes up. Boot logs supply earlier events, with gaps in what can be seen.

## What the evidence supports

**Working explanation.** A splayed joint can initialize in an adjacent rotor sector. A controller tracking a nominal stand trajectory in that coordinate system could drive one side to the wrong physical pose while reporting plausible joint values. The period calculation, posture dependence and normal folded trials support this explanation. The investigation lacks an independent output-angle measurement showing a wrong sector on a failing boot. Three successful folds establish a practical mitigation on this unit, not a failure probability.

**Operator practice.** Finish in StandDown. With power off, tuck the hips and fold the shins against the thighs before cold boot. Keep clear as power comes on. If the robot rises unevenly, use the independent stop/damping, power off and refold. The reported trials required no change to the factory zero offsets.

[Back to the user guide](../../README.md)
