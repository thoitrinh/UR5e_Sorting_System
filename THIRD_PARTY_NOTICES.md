# Nguồn tham khảo và ghi nhận bên thứ ba

Dự án sử dụng hoặc tham khảo các dự án/mô hình mã nguồn mở sau. Các thành phần này
được ghi nhận theo nguồn tương ứng; việc ghi nhận không có nghĩa các tác giả upstream
là tác giả của toàn bộ hệ thống phân loại được trình bày trong repository này.

| Thành phần | Nguồn | Ghi chú giấy phép |
|---|---|---|
| Mô tả URDF và mesh robot Universal Robots (bao gồm UR5e) | https://github.com/UniversalRobots/Universal_Robots_ROS2_Description | Repository ghi BSD-3-Clause cho phần lớn nội dung. Một số mesh/đồ họa robot có điều khoản riêng của Universal Robots; cần giữ nguyên thông báo và tuân thủ điều khoản áp dụng cho đúng tài sản được sử dụng. |
| ROS 2 driver, controller và description cho Robotiq Gripper (ban đầu hỗ trợ 2F-85) | https://github.com/PickNikRobotics/ros2_robotiq_gripper | BSD-3-Clause theo repository. Dự án upstream lưu ý đây là dự án cộng đồng, không được Robotiq tài trợ hoặc duy trì. |
| Gói ROS cho Robotiq 85 và Hand-E | https://github.com/omron-sinicx/robotiq-cri | Ghi nhận nguồn tham khảo. Chưa xác minh được giấy phép áp dụng cho đúng mesh/tệp được dùng; cần kiểm tra LICENSE và giữ nguyên các thông báo bản quyền trước khi phân phối lại các tệp đó. |
| ROS-based Universal Robot utilities / Gazebo / MoveIt 2, gồm các tiện ích `ur_python_utilities` | https://github.com/cambel/ur3 | Repository công bố giấy phép MIT. Giữ lại LICENSE và thông báo bản quyền đi kèm khi sử dụng/phân phối mã nguồn thuộc repository này. |

## Tác giả dự án

- **Tác giả / Người thực hiện dự án:** Võ Thới Trinh.
- **Công cụ hỗ trợ phát triển:** ChatGPT (OpenAI), được sử dụng như công cụ hỗ trợ kỹ thuật.

Các dự án bên thứ ba nêu trên chỉ được ghi nhận đối với những thành phần thực sự được sử dụng
hoặc tham khảo. Vui lòng đối chiếu các tệp LICENSE/NOTICE trong phiên bản mã nguồn đang dùng
trước khi phát hành hoặc phân phối lại.
