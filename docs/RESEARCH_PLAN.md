# Research plan: a robot operator that measures and decides, with a traceable instrument

Working notes, not a result. Everything below marked **(sim)** was measured in the simulator only; nothing
here has been validated on the real arm yet, and the literature has **not** been checked for novelty.

## The idea in one paragraph

Vision-language-action (VLA) and imitation policies (ACT, SmolVLA, ...) are good at *doing* - reaching, grasping,
placing - and poor at *quantities*: a network that outputs "31.4 mm" cannot be traced to a standard. So split the
roles. The **instrument** (a calibrated depth camera and the gripper used as a caliper) produces the number,
with an uncertainty budget that does not depend on the network. The **policy** is the *operator*: it understands
the instruction, handles the part, presents it to the instrument, reads the result off the robot's own state and
acts on it (sort, accept, reject, re-measure). The claim to test is that the *decision* is reliable and that the
*measurement stays as good as the instrument* when a learned policy runs the workflow.

## Related work found so far (a first pass, December 2026 - not a literature review)

- **FRAME** (arXiv 2609.14219, Chen et al., UConn / US Army DEVCOM GVSC, Sept 2026): "Task-Specified Active
  Metrological Inspection with Measurement-Steered VLA Manipulation and Deterministic Evidence Gating". The
  closest work found, and it already uses the same split of roles: learned pi0.5 manipulation, deterministic
  calibrated measurement (a Keyence laser profiler on a second arm), and a gate that lets only deterministic
  evidence decide PASS. Physical experiments only, on high-end hardware. Details here are from the abstract and a
  truncated read of the paper; read it in full before citing numbers.
- VLA uncertainty quantification (e.g. arXiv 2507.17049, 2603.18342): the *policy's* uncertainty, not
  measurement uncertainty in the GUM sense.
- Conformity assessment with guard bands (JCGM 106, ISO 14253-1, UKAS LAB 48): the established theory. The first
  search found nothing on learned policies choosing or using guard bands - an absence of search hits, not a proof.
- A contact "gripper as caliper" is used in industry; no ACT / VLA policy that sorts by it turned up.

**So "a VLA that measures and decides with a traceable instrument" is not new by itself.** What can still be:
a *low-cost, open, simulated and reproducible* benchmark of it (FRAME is physical-only); the *contact* gripper
gauge as the instrument next to a depth camera, with the choice of instrument learned; decision quality
*as a function of distance to the limit* against the instrument's uncertainty; guard bands with a learned
re-measure action; and a sim-to-real study with gauge blocks. Position the work against FRAME explicitly.

## What exists now (the experimental platform)

| Piece | Where | Measured (sim) |
| --- | --- | --- |
| Depth camera L x W x H | `core/measure.py` | ~0.5 mm mean error with stereo-like noise, 90 objects |
| Gripper gauge (caliper) | `core/gripper_gauge.py` + `core/sim_skills.py` | ~0.1 mm after 4-block calibration |
| Scripted expert, measure-and-sort | `core/sim_expert.py` | 20/20 episodes placed |
| Demonstration generator | `tools/generate_sim_dataset.py` | ~7 s per episode, labels include true / camera / gauge size |
| Closed-loop policy runner (sim) | `core/sim_policy.py`, `tools/eval_policy_sim.py` | - |

## Experiments worth running

1. **Decision accuracy versus distance to the threshold** - the figure metrologists recognise. For each
   policy (scripted, ACT, SmolVLA), plot P(correct sort) against |true width - threshold|, next to the
   instrument's own uncertainty. A good operator is limited by the instrument, not by itself: the curve should
   fall exactly where the instrument's uncertainty says it must.
2. **Guard bands and a re-measure branch.** Near the limit a single reading cannot decide reliably (ISO 14253-1,
   JCGM 106: specific vs global risk). Add a third outcome - "re-measure" or a "check" bin - for readings within
   a guard band, and measure the trade between false accepts / rejects and time. Question: does an imitation
   policy *learn* to use it when the expert does, i.e. does it learn when a measurement is not good enough?
3. **Which instrument, when.** Camera: fast, ~0.5-1 mm. Gauge: slow, ~0.1 mm. An expert that only gauges parts
   whose camera estimate is within a few sigma of the limit spends time where it buys accuracy. Can a policy
   learn that cost-aware rule from demonstrations?
4. **The instruction carries the specification.** Today the threshold is fixed at 40 mm, so a policy can ignore
   the words. Randomise it (and add a tolerance form: "accept 30 +/- 2 mm", or the measured dimension: length
   vs width) so the language is necessary. Then test unseen thresholds - does it read the spec or memorise?
5. **Robustness of the *measurement path*.** Randomise what a real cell would drift in: camera scale and
   tilt, gripper compliance, depth noise, lighting. The question is not whether the policy copes with a
   disturbed *scene* (the usual robustness study) but whether a wrong calibration is *noticed* or silently
   produces wrong sorts.
6. **Sim to real.** The decisive one for a measurement paper. Calibrated gauge blocks (with a certificate)
   on the real B601-DM + RealSense: the real error and a proper uncertainty budget (GUM, Type A and B terms:
   camera, gauge, repeatability, temperature, calibration), next to the simulator's numbers.

## What a reviewer will ask (answer these early)

- **Why a learned policy when a script already gets 20/20?** The honest answer has to come from experiments
  where the script cannot follow: new thresholds given in words, unseen shapes, clutter, a changed layout,
  multi-step instructions ("measure all three, sort by length"). Without such a case the baseline wins.
- **Is the measurement traceable?** Only if every number comes from the calibrated instrument and the
  calibration chain is documented. Do not report millimetres produced by a network.
- **Is it sim-only?** A sim-only paper is a benchmark / workshop paper at best. Real-arm validation (item 6) is
  what makes it a measurement result.
- **Statistics.** Enough trials for a confidence interval on a success rate (Wilson interval), several training
  seeds, and held-out scene seeds (the evaluator uses seeds the generator never does).

## Possible shapes of the paper

- **Benchmark / dataset** (lowest risk): open simulator, demonstrations with ground-truth and instrument labels,
  evaluation protocol, baselines. Fits a robotics or datasets workshop.
- **Method + measurement** (stronger): items 1-3 plus the real-arm validation of item 6. Venues to consider:
  instrumentation and measurement (IEEE I2MTC, IEEE Trans. Instrum. Meas., *Measurement*, ACTA IMEKO) or
  robotics (ICRA / IROS workshops, RA-L). Check each venue's scope and deadlines yourself.
- A preprint first (arXiv, or engrXiv for an engineering audience) is cheap and gives a citable date.

## Next steps

1. ACT baseline on the fixed-threshold, single-object data (in progress).
2. Randomised thresholds + three objects + instruction -> SmolVLA (RTX 4090).
3. Re-measure / guard-band branch in the expert.
4. Literature search to find what already exists and to position the contribution.
5. Real-arm measurements with gauge blocks.
