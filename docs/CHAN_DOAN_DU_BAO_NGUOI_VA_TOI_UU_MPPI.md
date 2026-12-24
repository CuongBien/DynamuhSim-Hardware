# Vì sao robot né người muộn và cách kiểm chứng trước khi đổi mô hình

**DynamuhSim Hardware · Full52, ETH và MPPI trên ROS 2 Jazzy**

> **Ưu tiên đầu tiên là xác nhận MPPI đang nhận dự báo nào và lần cuối cảm biến thực sự nhìn thấy người là khi nào.** Ở nhánh Web V3, một bản tin vừa đến vẫn có thể chứa vị trí người đã được ngoại suy. Nếu người vừa rẽ, robot có thể tiếp tục dự báo theo hướng cũ dù lưới được cập nhật đều.

### Ba kết quả chi phối quyết định tối ưu

- Full52 dự báo vị trí sau 1,2 giây với sai số trung bình **19,3 cm khi đi thẳng** và **76,7 cm khi rẽ trái** trên tập kiểm thử. Sai số chung 24,3 cm che khuất nhóm rẽ.
- V3 nhìn trước 3,5 giây bằng cách kéo dài vận tốc. Trong nhóm rẽ trái, riêng phép ngoại suy đó sai trung bình **3,02 m** tại mốc cuối. Nên dùng nó để cảnh báo sớm, rồi cập nhật quyết định theo quan sát mới.
- Nhiều nhóm đã chạy dự báo quỹ đạo trên robot vật lý. Kết quả của họ cho thấy cần đo cả thời điểm nhường, độ giật và khả năng đi tiếp. Điểm dự báo tốt hơn chưa đủ để kết luận robot sẽ né mượt hơn.

## 1. Đối chiếu đúng phiên bản trước khi sửa

Báo cáo đối chiếu ba commit có trong kho Git cục bộ. Các tệp liên kết trực tiếp thuộc nhánh đang mở tại thời điểm viết. Chưa có log xác nhận commit nào đang chạy trên Jetson ở lần người rẽ trái mà robot vẫn bám tuyến.

| Nhánh và commit | Mặc định khi gọi `start_web_nav.sh` | Khi mất quan sát |
|---|---|---|
| `feat/refactor-hardware` · `4b4720a` · nhánh đang mở | Social tắt. Khi bật `mppi`, MPPI chấm lưới Full52. Nhánh này chưa có V3. | Sau khoảng trống trên 200 ms, tracker loại ID cũ. |
| `codex/social-v3-full52-predictive` · `1347297` | Web mặc định tắt social. Muốn dùng V3 cần `social_mode:=mppi social_profile:=full52 social_planning:=predictive`. | Giới hạn 200 ms. |
| `feat/refactor-hardware-social-v3` · `380b4ca` · bản V3 tích hợp Web | Script Web mặc định chọn `mppi`, `full52`, `predictive`, `fused`. Có thể ghi đè khi khởi chạy. | Tracker có thể ngoại suy tối đa 500 ms cho ID đã đủ lịch sử khi vẫn nhận được các khung mới. |

Các mặc định trên chỉ áp dụng cho script Web tương ứng. Gọi trực tiếp `navigation.launch.py` hoặc chạy demo có thể cho cấu hình khác. `shadow` đưa lưới sang `/shadow/grid` để quan sát. Chỉ chế độ `mppi` thêm `SocialGridCritic` đọc `/social/grid`. Thấy đường cam trên RViz chưa xác nhận MPPI đang dùng nó.

**Trạng thái trên thiết bị của dự án.** [Nhật ký Jetson](E09_DEPTH_STGCNN.md#kết-quả-kiểm-tra-trên-jetson-của-dự-án) ghi nhận chạy TensorRT, phát lại dữ liệu hành lang và kiểm tra đăng ký topic khi controller chưa hoạt động. Thử nghiệm V3 ở mục 4 dùng bộ tối ưu Nav2 thật với dữ liệu tổng hợp. Chưa có bằng chứng ở đây về V3 điều khiển robot đang chạy giữa người thật.

## 2. Những phần đang có vấn đề

Các đường dẫn rút gọn dưới đây tính từ `ros2/mecanum_social_grid/` tại commit `380b4ca`, trừ khi ghi khác. Có thể đọc mã của nhánh khác mà không đổi nhánh bằng `git show 380b4ca:ros2/mecanum_social_grid/scripts/tracking.py`.

### P0 · Lỗi tích hợp và chẩn đoán đã xác nhận trong mã

| Vị trí | Vấn đề và biểu hiện có thể gặp | Cách sửa và phép kiểm tra |
|---|---|---|
| `scripts/stgcnn_node.py`, hàm `fused_points()` và `process()` | Bộ hợp nhất LiDAR và RGB-D đã phát ID, vận tốc, độ bất định, tuổi từng nguồn và trạng thái theo dõi. Hàm chỉ giữ XY rồi dùng tracker khác ghép ID lại. Hai người gặp nhau có thể bị tráo lịch sử. | Giữ ID gốc cho nguồn `fused`, mang theo vận tốc và độ bất định. Đo số lần đổi ID khi hai người đi cắt nhau, đối chiếu với video có nhãn. |
| `scripts/tracking.py`, `Track.coast()` và `Tracker.step()` · `msg/TrackForecast.msg` | Nguồn hợp nhất có thể phát `COASTED` khi thiếu phép đo. Node nhận XY này như quan sát mới. Khi đối tượng biến mất khỏi bản tin, tracker phía sau còn có thể ngoại suy tiếp. Bản tin chuyển cho MPPI thiếu mốc đo thật cuối cùng của từng người. | Chỉ cho một tầng chịu trách nhiệm ngoại suy. Truyền ID, mốc đo thật, trạng thái và độ bất định đến critic. Không dùng tọa độ tự suy ra để làm mới tuổi phép đo. Kiểm tra bằng cách che khuất rồi cho người đổi hướng. |
| `scripts/social_check.py`, `report_waiting()` và [cấu hình critic](../ros2/dynamuhsim_navigation/dynamuhsim_control/social.py) | Công cụ kiểm tra chỉ nhận `yolo_rgbd` và `depth`, trong khi Web V3 mặc định `fused`. Công cụ và cảnh báo RViz dùng mốc 250 ms. Node chấp nhận đầu vào fused đến 400 ms. Launch đặt giới hạn của critic là 600 ms. Có thể thấy báo cũ dù MPPI vẫn chấm lưới. | Bổ sung nguồn fused. Hiển thị riêng tuổi phép đo, tuổi bản tin khi phát và tuổi lưới khi chấm. Kiểm tra tại 249/251, 399/401 và 599/601 ms. Giữ rõ mục đích từng ngưỡng. **Đã sửa trong `social_check.py`.** `report_waiting()` vẫn dùng 250 ms. |

**Đã tái hiện trường hợp mất ID.** Cho một người đi thẳng 0,5 m/s, quan sát 10 Hz trong 1 giây, sau đó đưa các khung rỗng vào tracker rồi phát hiện lại. Với khoảng cách giữa hai phép đo là 0,3 hoặc 0,5 giây, hai bản đầu tạo ID mới, bản `380b4ca` giữ được ID cũ. Ở 0,6 giây cả ba đều tạo ID mới. Phép thử này chỉ kiểm tra tracker. Nếu cả luồng ngừng phát thì không có khung mới để tạo lưới.

### P1 · Giới hạn thuật toán đã xác nhận

1. **Người mới xuất hiện chưa có dự báo động ngay.** `resample()` cần 8 điểm cách nhau 0,1 giây với Full52, tức 0,7 giây lịch sử liên tục. ETH cần 2,8 giây. Trong lúc chờ, lưới lặp vị trí hiện tại. Đây là chi phí khởi tạo hoặc khởi tạo lại ID, không phải thời gian chờ mỗi lần suy luận. Thử dự báo ngắn bằng vận tốc từ phép đo thật trong giai đoạn chờ và gắn độ tin cậy thấp.
2. **Mô hình nhận biết cú rẽ chủ yếu sau khi XY thay đổi.** `scripts/stgcnn_core.py` dùng chuỗi dịch chuyển và chênh lệch dịch chuyển giữa người với người. Đồ thị không trực tiếp biểu diễn khoảng cách tuyệt đối, hướng đầu, vai, cửa phòng hay kế hoạch của robot. Khi hai lịch sử XY giống nhau, model thiếu tín hiệu để phân biệt người sắp rẽ với người tiếp tục đi thẳng.
3. **Lưới chỉ thể hiện một quỹ đạo trung bình.** `Predictor.__call__()` lấy hai trong năm kênh đầu ra. Độ rộng Gaussian hiện cố định ở 0,45 m. Ba kênh còn lại chưa được dùng để tính độ bất định. Cần kiểm tra cách huấn luyện và hiệu chuẩn trước khi diễn giải chúng thành xác suất. Có thể thử nhiều quỹ đạo kèm trọng số khi người đứng ở ngã rẽ.
4. **Cửa sổ chấm lưới ngắn hơn thời gian MPPI tối ưu.** [Cấu hình Nav2](../ros2/dynamuhsim_navigation/config/nav2_mecanum.yaml) đặt 35 bước × 0,05 giây = 1,75 giây. Với Full52, `src/critic.cpp` chỉ lấy mẫu đến 1,2 giây tính từ lúc quan sát. Nếu lưới đã 0,16 giây tuổi, còn 20 bước trọn vẹn, tương ứng 1,0 giây. Ở 0,48 m/s, robot chỉ tiến khoảng 0,48 m trong đoạn đó. Đây là quãng robot dự kiến đi được, không phải tầm nhìn camera.
5. **V3 có thể nhường quá mạnh.** `src/predictive.hpp` so sánh các giả thuyết theo khoảng cách gần nhất. Giả thuyết vận tốc xa vẫn có thể kích hoạt nhường dù độ tin cậy giảm trong một phần chi phí. Khi hết đoạn tuyến cục bộ, vị trí tham chiếu dừng ở cuối tuyến. Cần ghi rõ xung đột xảy ra trên đoạn có tuyến hay ở phần giữ nguyên vị trí, sau đó đánh giá tỷ lệ nhường nhầm.

### P2 · Cần log để xác định nguyên nhân trên robot

Chưa có đủ dữ liệu để quy trách nhiệm cho GPU, mất TF, trượt bánh hoặc trọng số bám tuyến. `PathFollowCritic` có trọng số 12 và social mặc định 6, nhưng mỗi thành phần tính chi phí khác nhau. So hai trọng số riêng lẻ không cho biết thành phần nào quyết định lệnh. Cần ghi chi phí của cùng một nhóm quỹ đạo đi thẳng, đi chậm và né ngang ở thời điểm xung đột.

## 3. Độ trễ và độ chính xác đo được

### Cú rẽ trái 90° ở tốc độ 1 m/s

Thử một người đã có đủ lịch sử, đổi từ hướng +X sang +Y, không nhiễu, không mất ID. Mỗi giá trị là góc từ vị trí hiện tại đến điểm dự báo sau 1,2 giây. Hướng mới đúng là 90°.

| Thời gian từ lúc rẽ | Full52 | ETH gốc | TUTR Full52, quỹ đạo xếp hạng đầu |
|---|---:|---:|---:|
| 0,1 s | 22,4° | −5,8° | 10,4° |
| 0,3 s | 63,1° | 1,8° | 66,2° |
| 0,7 s | 91,0° | 23,7° | 90,5° |

Full52 và TUTR mất vài lần cập nhật để đổi hướng. ETH dự báo xa hơn nhưng phản ứng chậm hơn trong tình huống này. Không nên dùng một cú rẽ tổng hợp để xếp hạng chung các model.

**Phân biệt thời gian tính toán với tuổi dữ liệu.** Trong lần đánh giá trên CPU máy phát triển, hàm `forecast()` Full52 có trung vị khoảng 0,22 ms và P95 khoảng 0,45 ms. Phép đo này không gồm camera, TF, dựng lưới hay điều khiển. Lần phát lại hành lang trên Jetson đã lưu ghi P95 YOLO 5,34 ms và P95 tuổi lưới khi phát 158,38 ms. Hai phép đo khác môi trường và phạm vi. Không cộng các P95 để suy ra độ trễ tổng.

### Sai số trên THÖR-MAGNI

Chấm lại trên 61.077 cửa sổ từ 10 phiên kiểm thử, tách khỏi 32 phiên huấn luyện và 10 phiên xác thực. Các cửa sổ có thể chồng lấn. Đã đối chiếu SHA-256 của Full52 trên cả ba commit với bản dùng đánh giá. Nguồn đối chứng là checkpoint TUTR trong dự án `mecanum-social-nav` và hồi quy vận tốc không đổi trên 8 điểm (CV8).

| Nhóm và chỉ số | Số cửa sổ | Full52 | TUTR | CV8 |
|---|---:|---:|---:|---:|
| Sai số trung bình 12 bước (ADE) | 61.077 | 11,9 cm | 10,9 cm | 15,2 cm |
| Sai số sau 1,2 giây (FDE) | 61.077 | 24,3 cm | 23,2 cm | 29,3 cm |
| FDE đi thẳng | 39.286 | 19,3 cm | 19,5 cm | 21,8 cm |
| FDE đổi hướng ít nhất 45° | 1.053 | 75,1 cm | 64,9 cm | 95,7 cm |
| FDE rẽ trái ít nhất 45° | 524 | 76,7 cm | 64,2 cm | 97,0 cm |
| FDE rẽ trái, thêm nhiễu 5 cm mỗi trục | 524 | 89,7 cm | 89,3 cm | 99,2 cm |

Phân nhóm theo góc giữa dịch chuyển 0,4 giây cuối của lịch sử và dịch chuyển 1,2 giây tiếp theo. Chỉ phân hướng khi hai đoạn dài tối thiểu 0,12 m và 0,36 m. Đi thẳng có góc lệch tối đa 15°. Rẽ trái là tập con của nhóm đổi hướng. Nhiễu Gaussian độc lập chỉ áp vào lịch sử, độ lệch chuẩn 0,05 m mỗi trục, seed 2026. Đây là phép thử độ nhạy, chưa đo nhiễu thực của D435i.

**Dấu vết để đối chiếu số liệu.** Trong kho `mecanum-social-nav`, `run/graph52/training.json` lưu cách chia tập, `run/xy_recheck.json` lưu kết quả gốc và mã kiểm tra tệp. Bảng trên chấm lại đường thực dùng trong lưới, có giữ vị trí với lịch sử dịch chuyển dưới 8 cm. Vì vậy FDE có thể chênh nhẹ so với đầu ra mạng thô. SHA-256 rút gọn của Full52 là `365263639e4182da`, của TUTR là `a73ef3e2cb562509`.

**Kết luận về đổi model.** TUTR giảm khoảng 12,6 cm sai số cuối ở nhóm rẽ trái sạch, nhưng chỉ giảm khoảng 0,4 cm khi thêm nhiễu. Nên ưu tiên chất lượng tọa độ và lịch sử ID trước khi chuyển model.

**Khoảng dự báo 3,5 giây của V3.** Trên 40.347 cửa sổ có đủ nhãn tương lai, sai số trung bình tại +3,5 giây của riêng nhánh vận tốc là 1,29 m. Với 447 cửa sổ rẽ trái, sai số là 3,02 m. Đây là phép đo ngoại suy vị trí người từ dữ liệu sạch. Không dùng con số này để suy ra khoảng hở thực giữa người và robot.

## 4. V3 đã cải thiện điều gì và còn thiếu bằng chứng nào?

Ở `1347297`, bài thử `test/check_optimizer.py` và `test/optimizer_probe.cpp` sử dụng Full52 ONNX, Nav2 Jazzy MPPI và bản đồ trống. Người đi 0,5 m/s, rẽ từ +X sang +Y trước khung đầu 0,4 giây. Tích phân lệnh ở 20 Hz trong 5,5 giây, không có motor, trượt bánh, trường nhìn camera hay bộ làm mượt vận tốc.

| Kiểu truyền động | Khoảng cách tâm nhỏ nhất khi chỉ chấm lưới | Khi bật V3 | Lần đầu V3 giảm dưới 0,35 m/s từ khung đầu |
|---|---:|---:|---:|
| DiffDrive | 0,22 m | 0,69 m | 0,10 s |
| Mecanum | 0,10 m | 0,75 m | 0,05 s |

V3 đã nhường sớm trong lượt thử này và trở lại 0,48 m/s sau khi người đi qua. Có thời điểm vận tốc tiến gần bằng 0. Cần đo độ giật và dừng thừa. Kết quả không xác nhận khoảng cách an toàn trên robot thật và chưa kiểm tra toàn bộ chuỗi hợp nhất của `380b4ca`.

## 5. Những hướng đã chạy trên robot vật lý

Ba nghiên cứu sau đều dùng dự báo trong vòng điều khiển robot. Các kết quả dưới đây thuộc hệ thống của từng nhóm. Phần có thể áp dụng cho DynamuhSim là phương pháp thử và cách tích hợp.

| Dự báo và planner | Bằng chứng triển khai | Bài học cho DynamuhSim |
|---|---|---|
| **Social-Implicit + MPC** | Robot giao hàng Continental Corriere, LiDAR 3D, hai RealSense D435, Intel NUC và RTX 2060. Điều khiển 10 Hz. Nhóm báo cáo sai số bình phương trung bình tốt hơn CV ở 8/10 bài thử và giảm độ giật 28,4% trong cảnh ba người. [Bài báo, mục 4](https://arxiv.org/pdf/2508.07079#page=4) | Thử như một đối chứng dự báo nhiều khả năng. Đo lại thời gian trên Orin Nano và kiểm tra phanh thừa. [Mã Social-Implicit của tác giả](https://github.com/abduallahmohamed/Social-Implicit) |
| **Social-GAN + MPC** | Robot tự cân bằng Honda Ballbot trong phòng thí nghiệm. Dự báo chính xác hơn CV nhưng nhóm không thấy khác biệt rõ về an toàn và thời gian điều hướng. [From Crowd Motion Prediction to Robot Navigation in Crowds](https://arxiv.org/pdf/2303.01424) | Giữ cùng bộ điều khiển, chỉ thay model để đo đóng góp của dự báo. Chấm cả hành trình và số lần nhường nhầm. |
| **EKF + vận tốc Gaussian + SH-MPC** | Clearpath Jackal, tối đa ba người, điều khiển 20 Hz. Dùng hệ thống ghi chuyển động bên ngoài để định vị và EKF ước lượng vận tốc. [Thử nghiệm trong bài báo IJRR](https://journals.sagepub.com/doi/10.1177/02783649251315203) | Có thể thử ngay việc dùng độ bất định từ bộ hợp nhất và nhiều kịch bản chuyển động. Robot dự án phải tự đo bằng LiDAR và RGB-D. Cần đánh giá sai số cảm biến riêng. |

**Bằng chứng ở mức dữ liệu robot.** [Robots That Can See](https://arxiv.org/abs/2309.17209) dùng vị trí, hướng đầu và khớp xương 3D trên dữ liệu thu từ robot di động. Đây là hướng phù hợp khi cần nhận biết ý định trước lúc tâm người đổi hướng. Chưa xác minh điều hướng vòng kín cho thiết lập này. Với TUTR Full52 của dự án, hiện có kết quả đánh giá quỹ đạo và thử với dữ liệu cảm biến tổng hợp. Chưa xác nhận điều hướng giữa người thật.

## 6. Quy trình tìm đúng tầng phản ứng muộn

Các lệnh sau chỉ đọc trạng thái. Chạy trong terminal đã nạp đúng workspace và cùng miền ROS với phiên điều hướng đang kiểm tra. Khi Web giới hạn DDS ở localhost, thực hiện trên Jetson.

```bash
git branch --show-current
git rev-parse --short HEAD
ros2 pkg prefix mecanum_social_grid
ros2 pkg prefix dynamuhsim_navigation
ros2 param get /controller_server FollowPath.critics
ros2 param get /controller_server FollowPath.SocialGridCritic.max_age
ros2 topic info -v /social/grid
timeout 5s ros2 topic echo /social/tracks --once
```

Trên bản V3 có thể kiểm tra thêm các lệnh dưới đây. Lệnh cuối chỉ áp dụng khi dùng nguồn `fused`. `/social/decision` cần MPPI đang chấm quỹ đạo, `predictive` bật và trọng số social khác 0.

```bash
ros2 param get /social_stgcnn social_planning
ros2 param get /social_stgcnn social_source
ros2 param get /social_stgcnn social_profile
timeout 5s ros2 topic echo /social/decision --once
timeout 5s ros2 topic echo /perception/fused_objects --once
```

| Quan sát | Nên kiểm tra tiếp |
|---|---|
| Có đường dự báo trong RViz nhưng thiếu `SocialGridCritic` hoặc thiếu subscriber `controller_server` trên `/social/grid` | Kiểm tra nhánh, workspace đã build, `off`, `shadow`, remap và trọng số. |
| ID đổi, `warming` tăng hoặc `coasting` kéo dài | So ID và tuổi LiDAR/camera trong `/perception/fused_objects` với lịch sử XY trên `/social/tracks`. Chỉ bản tích hợp mới có bộ đếm `coasting`. |
| `age_ms` lớn nhưng `compute_ms` nhỏ | Đo thời gian từ camera, đồng bộ RGB-D, hàng đợi fusion và chờ TF. Với fused, kiểm tra thêm tuổi phép đo từng nguồn. |
| `BASE` hoặc `GRID` kéo dài | `BASE` nghĩa là critic chỉ dùng các thành phần nền. `GRID` nghĩa là có lưới nhưng chưa có giả thuyết V3 hợp lệ. Kiểm tra tuổi, frame, người có đủ lịch sử và kiểu bản tin. |
| `KEEP` dù đường dự báo cắt tuyến | So thời điểm đến điểm cắt của người và robot. Hai đường cắt nhau ở hai thời điểm khác nhau có thể không cần nhường. Kiểm tra cả độ dài tuyến cục bộ. |
| Đã có `YIELD` hoặc `STOP` nhưng robot chưa giảm tốc | So quỹ đạo MPPI, lệnh sau bộ làm mượt, lệnh motor và odometry. Quyết định V3 là ưu tiên mềm. `weighted_spread` đo chênh lệch chi phí social giữa ứng viên, chưa chứng minh ứng viên nào được chọn. |

**Cách đọc dự báo xung đột.** Trên tuyến giả định robot tiếp tục đi, TTC là thời gian đến lần đầu hai tâm cách nhau không quá 0,65 m, TCPA là thời gian đến lúc gần nhất và DCPA là khoảng cách hai tâm lúc đó. TTC ở đây là thời gian vào vùng đệm. Giá trị −1 báo thiếu mốc tương ứng. Ngưỡng 0,65 m là tham số thử nghiệm.

## 7. Thứ tự tối ưu và tiêu chí quyết định

| Thứ tự | Thay đổi cần thử | Điều kiện để giữ thay đổi |
|---|---|---|
| 1 · Đo đúng | Đồng bộ chẩn đoán nguồn fused, tuổi từng người và cấu hình thực tế. Ghi thời điểm quan sát cú rẽ, dự báo đổi hướng, MPPI đổi lệnh và robot giảm tốc. | Phân tách được trễ cảm biến, dự báo, planner và chấp hành cho mỗi sự kiện. |
| 2 · Ổn định lịch sử | Giữ ID fusion, phân biệt quan sát thật và ngoại suy, kiểm soát thời gian mất dấu. So với tracker cũ trên cùng bản ghi. | Ít đổi ID và ít khởi tạo lại hơn, không tăng thời gian giữ người đã rời vùng quan sát. |
| 3 · Điều chỉnh V3 | Dùng độ bất định đã hiệu chuẩn cho phần dự báo xa. Giảm ảnh hưởng của giả thuyết yếu và tăng trọng số khi quan sát mới xác nhận xung đột. | Nhường sớm hơn ở giao cắt cùng lúc, giảm phanh gấp và không tăng nhường nhầm khi người rẽ ra xa. |
| 4 · So sánh model | Giữ nguyên tracker và MPPI, lần lượt thử CV8, Full52, TUTR rồi Social-Implicit. Thử thêm tín hiệu vai, đầu và bản đồ nếu vẫn cần biết ý định sớm hơn. | Chỉ thay model khi cải thiện cả kết quả trên nhóm rẽ và hành vi vòng kín, đồng thời giữ được nhịp điều khiển 20 Hz trên Jetson. |

**Bộ tình huống tối thiểu đề xuất.** Người đi thẳng đối đầu, rẽ trái hoặc phải cắt tuyến, rẽ ra xa, đi qua trước robot, dừng giữa đường, bị che khuất rồi đổi hướng, hai người đi cắt nhau, lối né ngang bị tường chặn. Giữ cùng bản đồ, vị trí xuất phát, tốc độ, chuỗi bảo vệ và loại truyền động khi so sánh. Chạy lại cùng bản ghi để đo nhận thức, tiếp theo mô phỏng vòng kín rồi thử có giám sát với vật mô phỏng.

**Chỉ số báo cáo cho từng tình huống.** Ghi số lượt, trung vị và P95 độ trễ từ lúc rẽ đến khi robot giảm tốc, tỷ lệ bỏ sót xung đột và nhường nhầm, khoảng hở nhỏ nhất tính theo biên robot, độ giật, số lần dừng, thời gian đi tiếp và tỷ lệ chu kỳ điều khiển vượt 50 ms. Ghi riêng các lượt không phản ứng. Đánh giá chất lượng dự báo bằng ADE, FDE và P90 FDE ở cùng mốc tương lai. Không dùng một mình sai số trung bình để duyệt triển khai.

**Quyết định đề xuất.** Dùng `380b4ca` làm mốc thử tích hợp, lưu kết quả đối chứng trước khi sửa. Bắt đầu từ ID và tuổi phép đo của nguồn fused. Sau đó đánh giá V3 với dự báo xa có độ bất định. Chỉ chuyển model khi bài thử trên robot xác nhận cải thiện. Giữ nguyên các lớp bảo vệ độc lập trong suốt quá trình.
