# stgcnn_robust.onnx and tutr_robust.onnx

Full52 (`stgcnn.onnx`) and TUTR (`tutr.onnx`) trained further. The originals are unchanged and stay the reference.

- Data: THÖR-MAGNI v2.0 (CC BY 4.0), the 52 sessions and the split by day of the original training:
  32 train, 10 validation, 10 test. The test day chose nothing here.
- Start: the weights in the two original files. Up to 100 epochs, patience 12, seeds 1 to 3, Adam.
- Half of the training scenes get position errors by distance as measured on this robot's tracker and fusion
  with simulated sensors, 0, 10 or 30 % lost frames, and sometimes half the frame rate. People turning 45 degrees
  or more get more weight.
- Epoch and seed were chosen on validation: Full52 seed 1 epoch 18, TUTR seed 3 epoch 15.
- The training loop of Full52 is new. The original one (mecanum-social-nav, 2c64b00) was not available. Its network and
  loss come from the authors of Social-STGCNN, see LICENSE-Social-STGCNN. TUTR uses the team's own trainer and loss,
  with weights per person. For its licence see NOTICE-TUTR.md.
- tutr_robust.onnx has the graph of tutr.onnx with the trained weights, because scripts/tutr_onnx.py depends on
  that graph. Its outputs equal those of the file exported after training.
- SHA-256:
  - stgcnn_robust.onnx 62f96c4a0e5ce34c42719d0423099e8d5c7ccf298cf6d94c32b922495adfa70d
  - tutr_robust.onnx 5df9efd6f95e0e86c98bcc5e9ed3a6d15307833efa4ac216726d7f137323adef
