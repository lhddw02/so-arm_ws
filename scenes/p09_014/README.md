# AOE p09_014 reconstruction

This scene comes from the finalized AOE replay for `p09_014_rgb.avi`. The video is in `/data/AOE/aoe/videos/task/p09_014/` and the replay is in `/data/AOE/aoe/retarget/retarget_p09_014_1115_r/automatic_grasp/fixed/`.

The scene keeps the AOE spawn poses and dimensions. The table and paper box retain their original static triangle surfaces. The two bottles retain their convex collision shapes and 0.15 kg dynamic masses. The importer computes their inertias from the hull volumes. The SO-101 is mounted near the centre of the box lid and faces the first bottle. The optional demo nudges that bottle, then lifts clear and returns to its starting pose.

The visual meshes use the reconstructed per-corner colors baked into OBJ textures. The three smaller visual objects were simplified to 55,000 faces each. Their separate collision meshes carry the AOE contact surfaces at full resolution.
