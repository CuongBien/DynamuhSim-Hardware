# jmid.onnx

The network of `social_profile:=jmid`: a joint diffusion model with 420,106 parameters that draws 20 futures of everybody
in the scene at once, 4.8 s ahead. Made by `tools/train_jmid.py`, written for this robot after

> S. Samavi et al. "SICNav-Diffusion: Safe and Interactive
> Crowd Navigation with Diffusion Trajectory Predictions", IEEE RA-L 2025, arXiv 2503.08858.

- No code or weights of the authors are used (their repository sepsamavi/safe-interactive-crowdnav is MIT). The same:
  one diffusion process for the whole group, 100 noise steps from 1e-4 to 5e-2, two DDIM steps, 20 samples.
  Different: one token per person, smooth components, a prediction of the clean future, and a second training
  stage that trains the two sampling steps with the energy score. See the head of `tools/train_jmid.py`.
- Data: THÖR-MAGNI v2.0 (CC BY 4.0), 26 of the 32 sessions of the train days, and the ETH/UCY scenes hotel, univ, zara1 and
  zara2. Six other sessions of the train days compared the variants, the scene eth is a place it never saw. The validation
  day chose nothing, the test day was not opened.
- Input noise as for `stgcnn_far.onnx`, see NOTICE-FAR.md.
- 26 minutes on the GPU of a Jetson Orin Nano, seed 1.
