# Introduction
This directory contains the 3D printed parts and printing instructions for the spider launcher

The main file is `spider_launcher.blend`, the components of which are exported to a number of `spider_launcher*.stl` files at a Blender scale factor of 1000 to give real size in millimetres. `_xY` on the end of an `stl` file name means you will need to print `Y` of those parts (e.g. two of `spider_launcher_nylon_line_guide_x2.stl`).

# Printing
All parts _should_ be printed in \[black\] ASA for UV safety, however care needs to be taken with `spider_launcher_winch_wheel.stl`: there must be NO distortion in the printed object, otherwise the motor may feel unnecessary resistance at some part of its rotation, increasing the likelihood of a stall.  If you are not completely sure of your ASA printing capabilities (e.g. your 3D printer is not inside a temperature-controlled chamber) then it may be better to print in PLA; after all, the spider launcher is only going out at night.

Use 15% in-fill, fastest speed, no supports required, brim if you think you need it, except for the following:

- `spider_eye_big_lens_x2` is the only part that should be printed in transparent PETG rather than ASA/PLA, following the advice (here)[http://www.meades.org/misc/big_round_button/big_round_button.html#transparent_petg_printing] for maximum transparency, supports on the print bed,
- `spider_launcher_nylon_line_guide_x2.stl`: print at a higher resolution (e.g. 0.1&nbsp;mm layer height) if you can, for a smoother edge,
- `spider_launcher_pole_bug_eyes.stl`: best sliced in half, width-wise, in your printer's slicer program, then both halves can be placed on their cut faces, printed (at 0.1&nbsp;mm layer for best curves) with supports on the print bed and cyanoacrylated together afterwards,
- `spider_launcher_pole_top_bracket.stl`: this is the bit that breaks in high winds, so go for 100% in-fill if you have the patience and, as with `spider_launcher_pole_bug_eyes.stl`, chop into two in the middle of the thickest part in your printer's slicer program and glue the two parts together afterwards with cyanoacrylate adhesive (which is plenty strong enough),
- `spider_launcher_winch_mount_motor_side.stl`, `spider_launcher_stay_end_x4.stl` and `spider_launcher_stay_pole_bracket_front.stl`: there is no way around having supports everywhere for these,
- `spider_launcher_winch_mount_non-motor_side_upper.stl`, `spider_launcher_winch_mount_non-motor_side_lower.stl`, `spider_launcher_winch_wheel.stl`, `spider_launcher_winch_wheel_nylon_line_bead_x2.stl`, `spider_launcher_box_speaker_housing.stl`, `spider_launcher_box_speaker_front.stl`, `spider_launcher_stay_pole_bracket_back.stl` and `spider_launcher_bracket*.stl` will require supports on the print bed.
- `spider_launcher_box_lid.stl`: supports will be rquired on the print bed and, since this is such a wide part, depending on your ASA printing situation, you may find it necessary to reduce the in-fill to 5% to get the part to print without warping away from the print bed.

Note: the motor-side winch cover was added somewhat as an after-thought, for improved weather-proofing when the spider launcher became the [present launcher](https://www.meades.org/misc/christmas_2026/christmas_2026.html#presents_to_the_moon).  It should be lightly tacked in place with your favourite not-too-difficult-to-remove glue.

# Stays
The `stay_*.stl` parts were added to stabilise the spider launcher pole against a wall in longer term use.  To use them, find some 12&nbsp;mm&nbsp;x&nbsp;34&nbsp;mm timber, cut it into four 500&nbsp;mm lengths and then cut a 6&nbsp;mm wide slot at least half way down the middle of each one (see picture below).  A pair of these are then placed back to back (think two tuning forks moving over each other in opposite directions, see picture below) and two 50&nbsp;mm long M6 bolts, preferably with wing nuts and nice wide washers, are used to fix each pair together, initially loosely, forming an adjustable-length stay.  A `spider_launcher_stay_end_x4.stl` should then be placed over the ends of both stays and holes drilled in the stay to fix the ends in place with four (e.g. 30&nbsp;mm long) M5 bolts with trapped nuts.  After a test assembly now is a good time to take the lot apart and give the wood a coat of paint.

Two M5 nuts should be slotted into the traps inside the rear front of `spider_launcher_stay_pole_bracket_front.stl` (see picture below) and these nuts used with `spider_launcher_stay_pole_bracket_back.stl` and another two (short, e.g. 12&nbsp;mm) M5 bolts to hold the bracket to the spider launcher pole.  One end of each stay then fits into the front of `spider_launcher_stay_pole_bracket_front.stl` and is held in place with two M8 bolts with trapped nyloc nuts, left slightly loose such that the stays can swivel.  The other ends of the stays should then be attached to a wall, e.g. swiveling on 8&nbsp;mm diameter hooks or similar.

With the pole in the desired position, the M6 wing nuts should be tightened to fix the lengths of the stays.

<img src="pictures_for_readme/wood_cut.jpg" alt="Wood cut" style="width:100%; height:auto;">

<img src="pictures_for_readme/nuts_trapped.jpg" alt="Trapped nuts in the rear front of the front pole bracket" style="width:100%; height:auto;">

<img src="pictures_for_readme/stays_assembled.jpg" alt="Stays assembled, not yet painted" style="width:100%; height:auto;">

<img src="pictures_for_readme/fully_assembled.jpg" alt="Fully assembled" style="width:100%; height:auto;">

<img src="pictures_for_readme/fitted.jpg" alt="Fitted" style="width:100%; height:auto;">