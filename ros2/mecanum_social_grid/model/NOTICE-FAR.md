# stgcnn_far.onnx

The far network of `social_profile:=near_far`: Social-STGCNN with the authors' layers (7,563 parameters), 8 positions and
12 predictions 0.4 s apart. Full52 (`stgcnn.onnx`) stays the near network. Made by `tools/train_far.py`.

- Data: THÖR-MAGNI v2.0 (CC BY 4.0), 26 of the 32 sessions of the train days, and the ETH/UCY scenes hotel, univ, zara1
  and zara2. Six other sessions of the train days chose the epoch and gave the blend and uncertainty (`FAR_BLEND`). The
  scene eth only decided between two network sizes. The validation day chose nothing in the network, the test day was not opened.
- Input noise by distance as measured behind this robot's fusion with simulated sensors, histories that began recently,
  missing people, any direction, 0.6 to 1.8 times the speed.
- The output is the change from walking straight on, added inside the graph. Training did not start from `stgcnn_eth.onnx`.
- Four minutes on two CPU cores, seed 1. A larger graph network was about 2 % better on the held-out sessions and up to
  15 % worse in the scene eth, so it was not used.
- Licence of the network code: see LICENSE-Social-STGCNN.
