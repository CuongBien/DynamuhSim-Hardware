
Website/Jetson integration and the disabled-by-default single command owner are
documented in [Website ROS integration](docs/website_ros_integration.md).

## D435i Depth + Social-STGCNN trên Jetson Orin Nano

Xem [hướng dẫn cài đặt, kiểm tra và ghép MPPI](docs/E09_DEPTH_STGCNN.md).
Chạy `bash setup_social.sh` một lần sau khi lấy nhánh. Để đo khi robot đứng
yên, giữ truyền động tắt và chạy `bash start_web_nav.sh social_mode:=shadow`.
Mặc định navigation tắt dự báo. Chỉ `social_mode:=mppi` thêm chi phí vào MPPI.
