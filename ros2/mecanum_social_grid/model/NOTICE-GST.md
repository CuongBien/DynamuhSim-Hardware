# gst.onnx

Gumbel Social Transformer (Huang, Li, Shin, Driggs-Campbell, IEEE RA-L 2022, https://arxiv.org/abs/2107.07056). Network
after https://github.com/tedhuang96/gst and `gst_updated` of https://github.com/Shuijing725/CrowdNav_Prediction_AttnGraph
at `3907731`, both MIT, see LICENSE-GST. The weights are our own, trained by tools/benchmark/train_gst.py.

- Input `position` (1, 8, N, 2): metres every 0.4 s until the last measurement, and `seen` (1, 8, N): 1 where the person was
  really seen. Output `params` (1, 12, N, 5): step, log sigma x and y, correlation, every 0.4 s.
- 67,269 parameters, all people attend to each other (no Gumbel selector).
- Trained on all scenes of ETH/UCY (the ETH scene with its real clock), the walkers of SDD train and validation, and 26 of
  the 32 THÖR-MAGNI v2.0 sessions of the train days (CC BY 4.0), with the position noise of this robot's fusion and randomly
  missing steps. The other six sessions chose the epoch and the seed and gave the constants in scripts/gst_core.py.
  The THÖR-MAGNI validation and test days were not used.
- SHA-256 911fc2cacd5a95f5ca5f6babdaa527fbfc86e5e27a7dac34c25c51f2c2b6ac76
