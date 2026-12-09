<div align="center">

# HỆ THỐNG PHÂN LOẠI SẢN PHẨM TỰ ĐỘNG SỬ DỤNG ROBOT UR5e

### Mô phỏng dây chuyền phân loại sản phẩm theo màu sắc với ROS 2 Jazzy, Gazebo Harmonic và MoveIt 2

![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)
![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-6A9A32)
![MoveIt 2](https://img.shields.io/badge/MoveIt-2-3C78D8)

</div>

---

## 1. Giới thiệu dự án

Dự án xây dựng mô hình mô phỏng dây chuyền phân loại sản phẩm tự động sử dụng robot công nghiệp **UR5e 6 bậc tự do**, kết hợp với tay gắp **Robotiq 2F-85**, hệ thống băng tải, camera nhận diện màu sắc và giao diện giám sát – điều khiển HMI.

Hệ thống được phát triển trên nền tảng **ROS 2 Jazzy**, mô phỏng trong **Gazebo Harmonic** và sử dụng **MoveIt 2** để lập kế hoạch, điều khiển chuyển động robot.

Các thành phần được tích hợp thông qua ROS 2. Người vận hành có thể khởi động hệ thống từ giao diện HMI Dashboard bằng một lệnh duy nhất.

## 2. Video và hình ảnh mô phỏng

### Video chạy thử hệ thống

## 🎬 Video mô phỏng UR5e Sorting System

Video trình diễn quá trình robot UR5e nhận diện, gắp và phân loại sản phẩm trên băng tải.

https://github.com/user-attachments/assets/5f431f23-a092-46f7-801f-f587a8372c6e

### Giao diện HMI Dashboard

Giao diện cung cấp các chức năng khởi động, dừng cấp phôi, tạm dừng, đặt lại và tắt mô phỏng; lựa chọn chế độ Auto/Manual; theo dõi trạng thái hệ thống, số lượng sản phẩm đã phân loại, tốc độ băng tải, hình ảnh camera, biểu đồ khớp robot và nhật ký vận hành.

![Giao diện HMI Dashboard](assets/hmi-dashboard.webp)

### Hình ảnh camera băng tải

![Camera giám sát băng tải](assets/camera-view.webp)

### Mô hình mô phỏng trong Gazebo

![Mô hình robot và khu vực phân loại trong Gazebo](assets/gazebo-scene.webp)

### Giao diện trực quan hóa RViz

RViz 2 được sử dụng để quan sát robot và trạng thái mô phỏng trong ROS 2.

![Mô hình robot UR5e trong RViz](assets/rviz-view.webp)

## 3. Chức năng chính

- Mô phỏng robot công nghiệp UR5e gồm 6 bậc tự do.
- Tích hợp tay gắp Robotiq 2F-85.
- Mô phỏng hệ thống băng tải vận chuyển phôi.
- Thu nhận hình ảnh từ camera và nhận diện màu sắc sản phẩm.
- Phân loại sản phẩm theo màu và đưa vào các thùng tương ứng.
- Sử dụng MoveIt 2 để lập kế hoạch và thực thi chuyển động robot.
- Trao đổi dữ liệu giữa các thành phần thông qua ROS 2 topics.
- Giám sát và điều khiển hệ thống thông qua HMI Dashboard.
- Hiển thị thống kê sản phẩm, trạng thái vận hành, hình ảnh camera và thông tin chuyển động robot.

## 4. Công nghệ sử dụng

| Thành phần | Công nghệ |
|---|---|
| Hệ điều hành | Ubuntu 24.04 LTS |
| Middleware robot | ROS 2 Jazzy |
| Môi trường mô phỏng | Gazebo Harmonic |
| Lập kế hoạch chuyển động | MoveIt 2 |
| Robot công nghiệp | Universal Robots UR5e |
| Tay gắp | Robotiq 2F-85 |
| Ngôn ngữ lập trình | C++ và Python |
| Hiển thị và giám sát | RViz 2 và HMI Dashboard |

## 5. Yêu cầu hệ thống

Dự án được xây dựng và kiểm tra trong môi trường:

- Ubuntu 24.04 LTS.
- ROS 2 Jazzy.
- Gazebo Harmonic và các gói tích hợp ROS – Gazebo cần thiết.
- MoveIt 2 và các gói ROS 2 Control tương ứng.
- `colcon` và `rosdep`.

Máy tính cần có cấu hình phù hợp để chạy đồng thời Gazebo, RViz/MoveIt và giao diện HMI. Hiệu năng thực tế phụ thuộc vào CPU, GPU, driver đồ họa và các gói phụ thuộc được cài đặt.

## 6. Cài đặt dự án

### Bước 1. Tải mã nguồn

```bash
git clone https://github.com/thoitrinh/UR5e_Sorting_System.git
cd UR5e_Sorting_System
```

### Bước 2. Nạp môi trường ROS 2 Jazzy

```bash
source /opt/ros/jazzy/setup.bash
```

### Bước 3. Cài đặt các gói phụ thuộc

```bash
rosdep install --from-paths src --ignore-src -r -y
```

### Bước 4. Biên dịch workspace

```bash
colcon build --symlink-install
```

### Bước 5. Nạp workspace

```bash
source install/setup.bash
```

**Lưu ý về rosdep:** Trong lần kiểm tra clone sạch của tác giả, `rosdep` có thông báo chưa tìm thấy khóa cho `ament_python` và `cartesian_controller_simulation`. Lệnh vẫn cài đặt các phụ thuộc có thể phân giải và quá trình `colcon build` sau đó hoàn tất. Nếu gặp thông báo tương tự trên máy khác, cần kiểm tra các khai báo phụ thuộc trong package tương ứng và cài đặt những gói phù hợp với bản ROS 2 đang sử dụng.

## 7. Khởi chạy toàn bộ hệ thống

Dự án đã tích hợp quá trình khởi động mô phỏng với HMI Dashboard. Sau khi build thành công và nạp workspace, chạy **một lệnh duy nhất**:

```bash
ros2 run ur5e_dashboard dashboard
```

Sử dụng các nút điều khiển trên HMI để vận hành hệ thống, bao gồm khởi động, dừng cấp phôi, tạm dừng, đặt lại, tắt mô phỏng và lựa chọn chế độ Auto/Manual.

> Đối với quy trình vận hành tích hợp, hãy khởi chạy bằng lệnh Dashboard ở trên. Không cần chạy riêng `simulation.launch.py` trong quy trình này.

## 8. Cấu trúc workspace

```text
UR5e_Sorting_System/
└── src/
    ├── cartesian_controllers/
    ├── color_detection/
    ├── conveyor_manager/
    ├── runtime_link_attacher/
    ├── ur5e_dashboard/
    ├── ur5e_pick_control/
    ├── ur5e_simulation/
    ├── ur_gripper_gz/
    ├── ur_gripper_gz_moveit_config/
    └── ur_python_utilities/
```

Các thư mục `build/`, `install/` và `log/` được tạo ra trong quá trình biên dịch tại máy người dùng; đây không phải là các thư mục mã nguồn cần thiết để đưa lên GitHub.

## 9. Kiểm tra phiên bản trên GitHub

Phiên bản mã nguồn công khai đã được tải về một workspace riêng và kiểm tra:

- Mã commit ban đầu: `6e74f83`.
- `colcon list` nhận diện 18 package.
- `colcon build --symlink-install` hoàn tất với 18 package.
- Lệnh `ros2 run ur5e_dashboard dashboard` đã được chạy thử từ workspace clone.

Kết quả chạy có thể khác nhau tùy cấu hình máy tính, driver đồ họa và các gói phụ thuộc được cài đặt.

## 10. Xử lý một số vấn đề thường gặp

### Không tìm thấy lệnh ROS 2 hoặc package

Mở terminal mới và nạp lại môi trường:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/UR5e_Sorting_System
source install/setup.bash
```

### Không tìm thấy lệnh Dashboard

Kiểm tra workspace đã build thành công và đã được source:

```bash
source /opt/ros/jazzy/setup.bash
source ~/UR5e_Sorting_System/install/setup.bash
ros2 pkg executables ur5e_dashboard
```

### Build gặp lỗi

Kiểm tra ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2, ROS 2 Control và các phụ thuộc của những package trong workspace. Khi xử lý lỗi, nên xem thông báo lỗi CMake/compiler đầu tiên thay vì chỉ xem các dòng cảnh báo cuối cùng.

---
## ⚠️ Hạn chế và hướng phát triển (Limitations & Future Improvements)

Mặc dù hệ thống đã tích hợp được robot UR5e, gripper Robotiq 2F-85, băng tải, camera nhận diện màu sắc và giao diện HMI trên ROS 2 Jazzy và Gazebo Harmonic, dự án vẫn còn một số hạn chế cần tiếp tục cải thiện.

### - Hạn chế của cơ cấu gắp (Gripper)

- **Hiện tượng xuyên vật thể (Object Penetration):** Trong một số tình huống, các ngón kẹp của Robotiq 2F-85 có thể xuyên qua hoặc đi sâu vào vật thể thay vì tiếp xúc đúng với bề mặt.
- **Độ ổn định khi gắp:** Khả năng giữ vật thể chưa thực sự ổn định trong mọi chu trình. Một số trường hợp robot đóng gripper nhưng vật thể không được giữ chắc hoặc không được nâng lên thành công.
- **Mô phỏng tiếp xúc:** Cần tiếp tục hiệu chỉnh các thông số vật lý, collision geometry và contact parameters để cải thiện độ chính xác khi kẹp vật thể.

### - Hạn chế trong lập kế hoạch chuyển động

- Một số tư thế gắp có thể khiến MoveIt 2 không tìm được nghiệm động học nghịch (IK solution).
- Quá trình lập kế hoạch quỹ đạo đôi khi thất bại khi robot tiến gần giới hạn khớp hoặc gặp ràng buộc va chạm.
- Cần tối ưu thêm thời gian lập kế hoạch và chuyển động để tăng tốc độ xử lý sản phẩm.

### - Hạn chế của nhận diện và phân loại

- Kết quả nhận diện màu sắc có thể bị ảnh hưởng bởi điều kiện ánh sáng, góc quan sát và vị trí vật thể.
- Cần cải thiện khả năng nhận diện khi nhiều vật thể xuất hiện đồng thời hoặc nằm gần nhau.
- Độ ổn định của quá trình đồng bộ giữa camera, băng tải và robot vẫn cần được đánh giá thêm trong các tình huống vận hành liên tục.

### - Hạn chế về tính thực tế của mô phỏng

- Môi trường Gazebo là mô hình mô phỏng, chưa thể phản ánh hoàn toàn ma sát, độ đàn hồi, lực tiếp xúc và sai số cơ khí của hệ thống thực.
- Kết quả hoạt động trong mô phỏng không đồng nghĩa hệ thống đã sẵn sàng triển khai trực tiếp trên robot vật lý.

### - Hướng phát triển trong tương lai

- Hiệu chỉnh collision geometry và thông số vật lý của Robotiq 2F-85 nhằm hạn chế hiện tượng xuyên vật thể.
- Cải thiện cơ chế phát hiện tiếp xúc và xác nhận trạng thái gắp trước khi thực hiện chuyển động nâng.
- Tối ưu thuật toán lập kế hoạch chuyển động và lựa chọn nghiệm IK.
- Nâng cao độ chính xác của nhận diện màu sắc và khả năng xử lý nhiều vật thể.
- Tích hợp cảm biến lực/mô-men xoắn để giám sát quá trình tiếp xúc và gắp vật thể.
- Tiến tới thử nghiệm trên hệ thống UR5e và gripper vật lý để đánh giá khả năng triển khai thực tế.


## 11. Nguồn tham khảo và ghi nhận bên thứ ba

Một số mô hình, mô tả robot, tài nguyên gripper và tiện ích ROS được xây dựng dựa trên hoặc tham khảo các dự án bên thứ ba. Danh sách nguồn và lưu ý giấy phép được ghi tại [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). Các nguồn tiêu biểu gồm:

- [Universal Robots – Universal_Robots_ROS2_Description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description) – mô tả robot UR và tài nguyên liên quan.
- [PickNik Robotics – ros2_robotiq_gripper](https://github.com/PickNikRobotics/ros2_robotiq_gripper) – ROS 2 integration cho Robotiq gripper.
- [omron-sinicx – robotiq-cri](https://github.com/omron-sinicx/robotiq-cri) – gói ROS liên quan đến Robotiq 85/Hand-E.
- [cambel – ur3](https://github.com/cambel/ur3) – tiện ích ROS cho Universal Robots.

Chỉ những thành phần thực sự được sử dụng hoặc tham khảo mới thuộc phạm vi ghi nhận tương ứng. Cần đối chiếu LICENSE/NOTICE của đúng phiên bản và đúng tệp tài nguyên trước khi phân phối lại.

## 12. Thông tin tác giả và ghi nhận đóng góp

**Tác giả / Người thực hiện dự án:** Võ Thới Trinh

**Hỗ trợ trong quá trình phát triển:** ChatGPT (OpenAI) – hỗ trợ trao đổi kỹ thuật, phân tích lỗi, đề xuất và rà soát một số nội dung mã nguồn, hướng dẫn kiểm thử và biên soạn tài liệu dự án.

**Quyền tác giả:** © 2026 Võ Thới Trinh. Nội dung mã nguồn và tài liệu do tác giả thực hiện được công bố trong repository này. Việc sử dụng, sao chép, chỉnh sửa hoặc phân phối cần tuân thủ giấy phép của dự án (nếu được bổ sung) và các quy định pháp luật hiện hành.

**Lưu ý:** Việc ghi nhận ChatGPT ở trên nhằm minh bạch về công cụ hỗ trợ trong quá trình thực hiện; không có ý nghĩa xác lập ChatGPT/OpenAI là đồng tác giả hoặc chuyển giao quyền sở hữu trí tuệ.

**Repository:** https://github.com/thoitrinh/UR5e_Sorting_System

---

<div align="center">

**ĐỒ ÁN MÔ PHỎNG HỆ THỐNG PHÂN LOẠI SẢN PHẨM SỬ DỤNG ROBOT UR5e**

*ROS 2 Jazzy · Gazebo Harmonic · MoveIt 2*

</div>
