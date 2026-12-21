# Phase 7 Y-axis face-corner clearance investigation

**Date:** 2026-12-20  
**Scope:** measurement only. No new insertion trial. Teacher v8, safety supervisor, collision geometry, ADR 0005, and the 0.1 mm penetration budget were not changed. Existing trial traces and configs were not overwritten.

Labels: FACT / MEASUREMENT / COMPUTED / ASSUMPTION / INFERRED / HYPOTHESIS / UNKNOWN / CONCLUSION.

Source records:
- Y-axis report: `experiments/2026-12-20-phase7-y-axis/REPORT.md`
- Axis traces: `experiments/2026-12-20-phase7-axis-isolation/traces/`
- Axis result: `robot/reports/data/phase7_axis_isolation.json`
- Authored scene: `simulation/isaac/usd/rj45_scene.usd`
- Clearance record: `robot/reports/data/phase7_y_clearance.json`
- Measurement script: `scripts/measure_phase7_y_clearance.py`

## 1. Methods and coordinate conventions

**FACT.** ADR 0004 port frame: origin at the jack opening centre on the face, x up, z into the jack, y = z × x. Logged tip pose is `[up, lateral, depth]` in that frame.

**FACT.** With jack rotation at zero, port lateral is world Y, port up is world Z, and port depth into the jack is world −X. `jack_shift_mm` is a world-frame fixture translation. A Y-only shift moves the settled port origin in world Y by the commanded amount. Port origin error after settle was 0.0 mm on these trials.

**MEASUREMENT.** The eight Y-only trials are axis-isolation ids 3, 4, 9, 10, 15, 16, 21, and 22. Outcomes remain those already recorded: one success at Y = +1.657 mm, seven failures.

**DEFINITION.** Loaded PhysX contact means a stored contact point with nonzero impulse and separation at or below 0.05 mm. Geometric signed clearance is positive inside the opening and negative outside. Supervisor overlap is the logged cube-frame overlap. These three quantities are separate.

**COMPUTED.** Plug pose at a logged step was reconstructed as follows:
- Tip position: measured `tip_world_mm`.
- Plug z axis: measured `plug_axis_world`.
- Roll about that axis: URDF FK of the measured `joint_deg`, using the authored `tip_in_tool` transform.
- Body and latch corners: authored USD transforms `body_in_tip` and `latch_in_tip`, applied to the reconstructed tip pose.

**COMPUTED.** Check against the same traces: FK tip versus measured tip differed by 0.0135 to 0.0145 mm. FK plug axis versus measured plug axis differed by 0.00029 to 0.00137 deg. The traces do not log a full plug rotation. Roll is therefore COMPUTED, not directly MEASURED.

**ASSUMPTION.** A pure Y translation of the fixture preserves the port-frame opening bounds measured on the authored zero-shift stage. The settle records show the port origin moved only in world Y, and the logged port axis stayed `[-1, 0, 0]`.

**FACT.** Contact logs store every collider pair, and they store at most 12 plug-fixture headers and 8 points per header. `max_impulse_norm` is computed before that truncation.

## 2. Exact geometry and transforms

All extents below were read from the authored USD collision cubes. They are the simulation geometry. Design dimensions are cited only as a cross-check.

### Plug collision cubes

**MEASUREMENT.** `/World/rj45_arm/tool0/held_plug/body` half-extents: 3.3000, 5.8420, 11.2400 mm. Full size 6.6000 × 11.6840 × 22.4800 mm. Contact offset 1.0 mm. Rest offset 0.

**MEASUREMENT.** `/World/rj45_arm/tool0/held_plug/latch` half-extents: 0.7005, 3.0500, 7.3025 mm. Contact offset 1.0 mm. Rest offset 0.

**MEASUREMENT.** `plug_tip` is 18.4800 mm along tool0 z. Body centre in the tip frame is `[0, 0, −11.2400]` mm, so the body nose lies on the tip plane. Latch centre in the tip frame is `[−4.0005, 0, −9.3025]` mm. The latch front is 2.0000 mm behind the tip. That 2 mm setback matches the scene builder and remains an ASSUMPTION of the fixture design.

**MEASUREMENT.** Cable is a visual cylinder in the scene builder. It has no collision API in that builder. First loaded pairs on these trials name the plug body.

**UNKNOWN.** The USD cubes have `CollisionAPI` and `PhysxCollisionAPI`. No mesh-approximation attribute was present. The PhysX cooked collider type is not recorded on the stage.

### Jack opening collision cubes

**MEASUREMENT.** Authored zero-shift jack cubes, world millimetres:

| cube | centre mm | half-extents mm |
|------|-----------|-----------------|
| top | −318.5000, −5.0736, 104.4163 | 8.5000, 7.9563, 1.0000 |
| bottom | −318.5000, −5.0736, 94.2163 | 8.5000, 7.9563, 1.0000 |
| left | −318.5000, 1.8827, 99.3163 | 8.5000, 1.0000, 4.1000 |
| right | −318.5000, −12.0299, 99.3163 | 8.5000, 1.0000, 4.1000 |
| ledge_left | −318.5000, −0.5206, 95.9000 | 8.5000, 1.4034, 0.6837 |
| ledge_right | −318.5000, −9.6265, 95.9000 | 8.5000, 1.4034, 0.6837 |
| back | −326.0000, −5.0736, 99.3163 | 1.0000, 5.9563, 4.1000 |

**MEASUREMENT.** Every jack cube has contact offset 1.0 mm and rest offset 0. The jack face is the front face of these cubes, at authored world X = −310.0 mm, which is port depth 0.

**MEASUREMENT.** Opening bounds from the USD inner faces, port frame, millimetres:
- top lip up = 3.4163
- main bottom / ledge top up = −3.4163
- slot bottom up = −4.7837
- left lip lat = 5.9563
- right lip lat = −5.9563
- ledge-left inner lat = 3.1496
- ledge-right inner lat = −3.1496

**COMPUTED.** From those USD extents, aligned centred body clearance is 0.1143 mm to each side lip and 0.1163 mm to the top and main-bottom lips. The limiting aligned corner clearance is 0.1143 mm.

**FACT.** The fixture design lists plug width 11.684 mm, body height 6.6 mm, opening 11.9126 × 6.8326 mm, and slot width 6.2992 mm. Slot height 8.2 mm is an ASSUMPTION in that design. The USD opening bounds match those design openings within 0.0001 mm. The clearance numbers used below come from the USD inner faces and USD plug extents.

### Pose at first loaded contact

**MEASUREMENT.** First loaded contact on every Y-only trial is step 7. Step 6 maximum impulse is 0. Tip depth at step 7 is between −0.0038 and +0.0095 mm.

| id | Y mm | port origin mm | tip up, lat, depth mm | pitch deg | yaw deg | roll deg |
|----|------|----------------|-----------------------|-----------|---------|----------|
| 3 | −1.2775 | −310.000, −6.351, 100.000 | −0.0140, −0.0016, 0.0021 | −0.023 | 0.035 | 0.584 |
| 4 | −2.5550 | −310.000, −7.629, 100.000 | 0.0081, 0.0009, −0.0016 | −0.027 | 0.040 | 1.164 |
| 9 | 1.6570 | −310.000, −3.417, 100.000 | 0.0299, −0.0128, 0.0095 | −0.036 | 0.068 | −0.629 |
| 10 | 3.3140 | −310.000, −1.760, 100.000 | 0.0580, −0.0142, 0.0072 | −0.043 | 0.053 | −1.394 |
| 15 | −2.9920 | −310.000, −8.066, 100.000 | 0.0146, 0.0016, −0.0012 | −0.030 | 0.041 | 1.358 |
| 16 | −5.9840 | −310.000, −11.058, 100.000 | −0.0528, 0.0149, −0.0038 | 0.006 | 0.044 | 2.698 |
| 21 | −1.3655 | −310.000, −6.439, 100.000 | −0.0163, −0.0045, −0.0010 | −0.022 | 0.035 | 0.625 |
| 22 | −2.7310 | −310.000, −7.805, 100.000 | 0.0118, 0.0011, −0.0013 | −0.028 | 0.040 | 1.241 |

**COMPUTED.** Pitch, yaw, and roll are port-frame angles of the reconstructed plug rotation. Full plug axes in the port frame are stored in `phase7_y_clearance.json`.

**MEASUREMENT.** Tip lateral error at this step stayed within 0.015 mm. Tip up stayed within 0.058 mm. The tip centre remained inside the aligned side clearance of 0.1143 mm.

## 3. Per-trial clearance

**COMPUTED.** Signed clearance of the four body nose corners, and of samples along the four nose edges, against the USD opening. At step 7 the nose-corner depths span at most 0.018 mm about the face, and tilt is below 0.08 deg. That nose rectangle is the plug cross-section at the opening. Edge samples did not produce a smaller clearance than the worst corner.

**COMPUTED.** Latch depth at step 7 is about −2.00 mm at the front and about −16.6 mm at the rear. The latch does not cross the face plane. Latch projection clearance is therefore not a face-contact clearance at this step.

| id | Y mm | result | nose min clearance mm | outside nose samples | roll-zero nose clearance mm | step-6 nose clearance mm |
|----|------|--------|-----------------------|----------------------|-----------------------------|--------------------------|
| 3 | −1.2775 | fail | 0.0429 | 0 | 0.1023 | 0.0514 |
| 4 | −2.5550 | fail | −0.0098 | 1 | 0.1082 | −0.0073 |
| 9 | 1.6570 | success | 0.0224 | 0 | 0.0864 | 0.0232 |
| 10 | 3.3140 | fail | −0.0828 | 2 | 0.0583 | −0.0857 |
| 15 | −2.9920 | fail | −0.0359 | 2 | 0.1017 | −0.0323 |
| 16 | −5.9840 | fail | −0.2078 | 4 | 0.0635 | −0.1921 |
| 21 | −1.3655 | fail | 0.0365 | 0 | 0.1000 | 0.0478 |
| 22 | −2.7310 | fail | −0.0213 | 1 | 0.1045 | −0.0183 |

**COMPUTED.** Roll-zero clearance keeps the measured tip position and the measured plug axis, and sets roll so the plug x axis follows port up. On all eight trials that counterfactual clearance stays positive, from 0.0583 to 0.1082 mm.

### Nose corners at first loaded contact

Coordinates are port `[up, lat]` mm. Clearance is signed millimetres.

**Trial 3, Y = −1.2775 mm, fail.** Corners: `[−3.2543, −5.8769]` 0.0794; `[3.3454, −5.8097]` 0.0709; `[−3.3734, 5.8065]` 0.0429; `[3.2263, 5.8737]` 0.0826. All four inside. Nearest lips: right, top, main bottom, left.

**Trial 4, Y = −2.555 mm, fail.** Corners: `[−3.1725, −5.9069]` 0.0494; `[3.4261, −5.7728]` −0.0098 outside the top lip; `[−3.4098, 5.7747]` 0.0065; `[3.1888, 5.9088]` 0.0475.

**Trial 9, Y = +1.657 mm, success.** Corners: `[−3.3340, −5.8182]` 0.0823; `[3.2656, −5.8907]` 0.0656; `[−3.2057, 5.8651]` 0.0912; `[3.3939, 5.7926]` 0.0224. All four inside. Tightest corner is the top-left corner, 0.0224 mm below the top lip.

**Trial 10, Y = +3.314 mm, fail.** Corners: `[−3.3831, −5.7742]` 0.0332; `[3.2149, −5.9347]` 0.0216; `[−3.0990, 5.9064]` 0.0499; `[3.4991, 5.7458]` −0.0828 outside the top lip.

**Trial 15, Y = −2.992 mm, fail.** Corners: `[−3.1460, −5.9170]` 0.0393; `[3.4522, −5.7605]` −0.0359 outside the top lip; `[−3.4229, 5.7638]` −0.0066 outside the main bottom; `[3.1752, 5.9202]` 0.0361.

**Trial 16, Y = −5.984 mm, fail.** Corners: `[3.5185, −5.6653]` −0.1022 outside the top lip; `[−3.0742, −5.9759]` −0.0196 outside the right lip; `[2.9686, 6.0058]` −0.0495 outside the left lip; `[−3.6241, 5.6951]` −0.2078 outside the main bottom. All four nose corners are outside.

**Trial 21, Y = −1.3655 mm, fail.** Corners: `[−3.2525, −5.8821]` 0.0742; `[3.3471, −5.8101]` 0.0692; `[−3.3798, 5.8012]` 0.0365; `[3.2198, 5.8732]` 0.0831. All four inside.

**Trial 22, Y = −2.731 mm, fail.** Corners: `[−3.1608, −5.9110]` 0.0453; `[3.4376, −5.7680]` −0.0213 outside the top lip; `[−3.4140, 5.7703]` 0.0023; `[3.1845, 5.9132]` 0.0431.

**COMPUTED.** On trials 4, 10, 15, 16, and 22, the reconstructed nose clearance was already negative at step 6, while the tip was still about 0.024 to 0.036 mm in front of the face. On trials 3, 9, and 21, step-6 clearance was still positive.

## 4. First contact location and responsible geometry

**MEASUREMENT.** Stored loaded pairs at step 7:
- trials 3, 4, 9, 21, 22: `body | jack/top`
- trial 10: `body | jack/top` and `body | jack/ledge_right`
- trial 15: `body | jack/top` and `body | jack/ledge_left`
- trial 16: `body | jack/top` and `body | jack/right`

**MEASUREMENT.** Stored loaded contact points lie on the jack face, port depth 0.000 mm. Top-lip points have up near 3.416 mm. Separations on the stored loaded points are between −0.002 mm and +0.036 mm.

| id | stored loaded geometry | representative point up, lat mm | logged normal | closest stored point to a nose corner mm |
|----|------------------------|----------------------------------|---------------|------------------------------------------|
| 3 | top lip | 3.4163, −5.8126 | `[0.971, 0.000, −0.240]` | 0.0710 |
| 4 | top lip | 3.4240, −5.7726 | `[1.000, −0.000, −0.000]` | 0.0022 |
| 9 | top lip | 3.4163, 5.7943 | `[1.000, 0.000, −0.000]` | 0.0225 |
| 10 | top lip; ledge_right | 3.5024, 5.7461; −3.4163, −5.7582 | `[1.000, 0.000, −0.000]`; `[0.936, 0.000, 0.353]` | 0.0033; 0.0368 |
| 15 | top lip; ledge_left | 3.4489, −5.7593; −3.4163, 5.7760 | `[1.000, −0.000, −0.000]`; `[0.968, 0.000, 0.253]` | 0.0034; 0.0139 |
| 16 | top lip; right face | 3.5730, −5.6732; −3.0202, −5.9737 | `[1.000, 0.000, 0.000]` | 0.0550; 0.0540 |
| 21 | top lip | 3.4163, −5.8105 | `[1.000, −0.000, −0.000]` | 0.0692 |
| 22 | top lip | 3.4350, −5.7673 | `[1.000, −0.000, −0.000]` | 0.0028 |

**MEASUREMENT.** On trials 4, 10, 15, and 22, a stored top-lip contact lies within 0.004 mm of the reconstructed nose corner that is outside the top lip. That is the first intersecting body corner on those trials, within the pose-check residual.

**MEASUREMENT.** Trial 16 stored contacts sit near the top-right and right-side nose region. The closest stored point is 0.054 mm from the nearest reconstructed nose corner. The right-wall points have lateral about −5.96 to −5.97 mm and normal along world +X, the face normal. The contact is on the front face of `jack/right`.

**MEASUREMENT.** Trial 10 ledge-right contact is 0.037 mm from the bottom-right nose corner. That corner remained inside the main opening by 0.033 mm. Trial 15 ledge-left contact is 0.014 mm from the bottom-left nose corner, which was outside the main bottom by 0.007 mm.

**UNKNOWN.** Stored headers do not contain the step maximum impulse on trials 3, 4, 9, 10, 15, 21, and 22. Trial 10 stored maximum impulse is 0.01541, while the step maximum is 0.02294. Additional loaded points in the unstored headers are UNKNOWN. Trial 16 stored maximum impulse equals the step maximum.

**MEASUREMENT.** Supervisor overlap at the same step: none on trials 3, 9, and 21; 0.0040 mm on trial 4; 0.0151 mm on trial 10; 0.0046 mm on trial 15; 0.0009 mm on trial 16; 0.0045 mm on trial 22. The logged supervisor cube on those nonzero overlaps is `jack/top`.

## 5. Successful trial versus the seven failures

**MEASUREMENT.** Trial 9, Y = +1.657 mm, is the only success. At first loaded contact its tip was `[0.0299, −0.0128, 0.0095]` mm, tilt 0.077 deg, reconstructed roll −0.629 deg. All four nose corners were inside. Minimum nose clearance was 0.0224 mm. Stored loaded contact was `body | jack/top`. Supervisor overlap was 0. The plug then seated.

**MEASUREMENT.** Trials 3 and 21 also kept all four reconstructed nose corners inside, with minimum clearance 0.0429 mm and 0.0365 mm. Both had stored top-lip contact, zero supervisor overlap, and roll near 0.6 deg. Both later entered about 2 mm and aborted on ledge overlap. Positive reconstructed face clearance did not make those two trials succeed.

**MEASUREMENT.** Trials 4, 10, 15, 16, and 22 each have at least one reconstructed nose corner outside the opening. Absolute roll on those trials is 1.164 to 2.698 deg. Absolute roll on the success and on trials 3 and 21 is 0.584 to 0.629 deg.

**MEASUREMENT.** At step 7, `joint_4` was 0.796 deg on the success, −0.738 and −0.789 deg on trials 3 and 21, and −1.470 to −3.400 deg or +1.765 deg on the five negative-clearance trials. The Y shift and the face joint configuration changed together on these eight trials.

**COMPUTED.** Pitch stayed between −0.043 and +0.006 deg. Yaw stayed between 0.035 and 0.068 deg. A 0.068 deg yaw moves a 5.842 mm half-width corner in depth by about 0.007 mm. Those pitch and yaw values do not move a corner across the 0.114 mm side clearance.

**COMPUTED.** With roll removed, every trial kept positive nose clearance. The tightest roll-zero case is trial 10, 0.0583 mm, where measured tip up is already +0.0580 mm.

## 6. Geometric interference, PhysX contact, and supervisor overlap

**COMPUTED.** Geometric interference of the reconstructed nose with the USD opening is present on trials 4, 10, 15, 16, and 22. It is absent on trials 3, 9, and 21.

**MEASUREMENT.** PhysX loaded contact is present on all eight trials, including the success and the two failures whose reconstructed nose stayed inside. On trials 3, 9, and 21 the closest stored top contact is 0.023 to 0.071 mm from the nearest nose corner, and the reconstructed corner is still inside the lip. Loaded separation on those contacts is about 0.03 mm, inside the 0.05 mm loaded threshold, while rest offset is 0.

**MEASUREMENT.** Supervisor overlap is 0 on trials 3, 9, and 21 at first loaded contact. It is a small positive cube overlap, 0.0009 to 0.0151 mm, on the other five trials. The supervisor did not abort any trial at this step. The later penetration aborts are after this first contact.

**CONCLUSION.** A loaded PhysX face contact, a negative reconstructed corner clearance, and a supervisor overlap are three different events. The success has the first without the second or the third. The five larger-roll failures have all three, or have loaded contact plus negative clearance with only a small overlap.

## 7. Conclusions

**CONCLUSION.** The near-perfect lateral tip alignment does not keep the plug cross-section clear of the jack lips. The USD body is only 0.1143 mm narrower than the USD opening on each side, and 0.1163 mm shorter than the opening vertically. A nose corner can leave the opening while the tip centre remains within 0.015 mm of the axis.

**CONCLUSION.** On the five failures with absolute roll of at least 1.16 deg, the reconstructed nose has negative clearance at first loaded contact. The stored top-lip contacts on trials 4, 10, 15, and 22 coincide with the outside top corner within 0.004 mm. Roll is the orientation term large enough to consume the USD corner clearance. Pitch and yaw are below 0.07 deg.

**CONCLUSION.** The successful +1.657 mm trial also produced loaded top-lip contact, but its reconstructed nose remained inside by 0.0224 mm and its roll was −0.629 deg. That trial shows that loaded top-lip contact can be followed by seating.

**CONCLUSION.** Trials 3 and 21 show the same face-contact pattern as the success, with reconstructed corners still inside, and then fail after about 2 mm of entry. Their later ledge abort is outside this face-clearance measurement.

**INTERPRETATION.** On these eight Y-only poses, larger absolute Y coincides with larger absolute roll and larger absolute `joint_4`. ADR 0005 records that the 5-joint arm does not independently command roll. The measurements support a roll-dependent corner clearance on this set. They do not establish that relation for untested Y values.

## 8. Unresolved hypotheses and limitations

**HYPOTHESIS.** PhysX reports loaded top-lip contact on trials 3, 9, and 21 because of contact generation inside about 0.03 to 0.07 mm, pose residual, or both. The pose check residual is about 0.014 mm. Trial 9 clearance is 0.0224 mm, close to that residual. Trial 3 clearance is 0.0429 mm, larger than that residual. Untested by an independent roll measurement.

**HYPOTHESIS.** The later ledge abort on trials 3 and 21 comes from contact after entry. This investigation stops at first loaded face contact.

**HYPOTHESIS.** Unstored contact headers contain the missing impulse on seven trials. The missing point locations are UNKNOWN.

**UNKNOWN.** Direct plug roll. The traces store the plug axis and the joints. Roll is recovered from FK.

**UNKNOWN.** PhysX collider cooking of the USD cubes, beyond the authored cube, contact offset, and rest offset.

**LIMITATION.** Eight existing Y-only trials. No new insertion run. Contact point details are truncated. Latch-slot height in the design remains an ASSUMPTION, although the opening bounds used here were measured from the USD ledges and bottom cube. Simulation only. Not a robustness claim. Not a sim-to-real claim. Rotation-only remains unstarted.
