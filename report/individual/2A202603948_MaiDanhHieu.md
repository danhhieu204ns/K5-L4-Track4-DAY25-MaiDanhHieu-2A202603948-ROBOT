# Báo cáo Day 25 · Robot

- Họ tên: Mai Danh Hiếu
- MSSV: 2A202603948
- Repo: https://github.com/danhhieu204ns/K5-L4-Track4-DAY25-MaiDanhHieu-2A202603948-ROBOT
- Nguồn: `src/robot/results.json`, `src/robot/results/*.csv`. Các kết quả dưới đây chỉ thuộc mô phỏng numpy 2D.

## 0. Dự đoán và kết quả

- **A — dự đoán đã ghi:** “Tôi dự đoán A* làm mượt với lookahead 0,6 m có tỉ lệ tới đích cao nhất ở 0,6 m/s vì đường ngắn và ít góc gắt hơn; lookahead 1,0 m dễ cắt sát vật cản.” Thực tế A* làm mượt, 0,3 m được chọn vì cùng 5/5 lượt tới đích nhưng nhanh hơn 0,6 m (12,8 so với 13,24 s trên tuning). Dự đoán đúng về planner, sai về look-ahead. Look-ahead ngắn bám góc chặt hơn.
- **B — dự đoán đã ghi:** “Tôi dự đoán ở 0,6 m/s, hành lang hẹp W 0,6 m cần lookahead khoảng 0,2 đến 0,4 m; khi W tăng lên 1,6 m, lookahead lớn hơn vẫn tới đích vì robot có thêm khoảng hở tại góc cua.” Đúng trên lưới tuning: W = 0,6 m đạt 5/5 tại 0,2–0,4 m, còn W = 1,6 m đạt 5/5 trên toàn bộ 0,2–1,4 m.

## 1. Tay máy và lưới

- IK với tới **117/200** điểm, đúng bằng số điểm nằm trong vành khuyên `0,1 ≤ r ≤ 0,7 m`; sai số FK lớn nhất **3,775e-16 m**.
- Điểm (0,5; 0,2) m có hai nghiệm (rad): khuỷu trên `(0,962; -1,403)` và khuỷu dưới `(-0,201; 1,403)`.
- Một ô vật cản được làm phồng bán kính 0,25 m trên lưới 0,05 m chiếm **81 ô**: đếm các cặp số nguyên `(di,dj)` thỏa `di² + dj² ≤ 25` (nếu không nằm sát biên).

## 2. TN A: planner × controller

Seed tuning, `v_ref = 0,6 m/s`. Mỗi ô ghi **tới đích/5; va chạm/5; thời gian trung bình của lượt thành công (s)**.

| Planner | `l_d=0,3 m` | `l_d=0,6 m` | `l_d=1,0 m` | Plan trung vị (ms) | Độ cong cực đại trung vị (1/m) |
|---|---:|---:|---:|---:|---:|
| A* | 5/5; 0; 13,21 | 4/5; 1; 12,88 | 4/5; 1; 14,16 | 22,94 | 14,39 |
| A* + làm mượt | 5/5; 0; 12,80 | 5/5; 0; 13,24 | 4/5; 1; 13,79 | 42,48 | 2,20 |
| RRT* | 5/5; 0; 12,87 | 5/5; 0; 13,33 | 4/5; 1; 13,81 | 2144,33 | 5,26 |
| RRT* + làm mượt | 5/5; 0; 12,82 | 5/5; 0; 13,25 | 4/5; 1; 13,79 | 2136,83 | 2,43 |

Theo quy tắc tới đích trước, thời gian sau, chọn **A* + làm mượt, `l_d=0,3 m`**. Trên 5 seed eval ở `v_ref=0,6 m/s`: **5/5** tới đích, **0** va chạm, thời gian trung bình **12,3 s**, CTE rms trung vị **0,026 m**, khoảng hở nhỏ nhất **0,055 m**. Trên tuning, A* thuần lập kế hoạch 22,94 ms so với RRT* 2144,33 ms; trung vị `n_expanded` của A* là **1085** ô, trung vị `n_nodes` của RRT* là **973** nút (`l_d=0,3 m`).

Cơ chế va chạm: ở `l_d=1,0 m`, cả bốn planner chỉ đạt 4/5; khoảng hở nhỏ nhất âm từ −0,003 đến −0,018 m. Look-ahead dài nhắm qua góc, robot cắt gần vật cản. Chẳng hạn A* thuần có CTE rms tăng từ 0,032 m tại 0,3 m lên 0,153 m tại 1,0 m, chênh **0,121 m**, đủ làm mất phần lớn khoảng hở 0,057 m ban đầu. Đây là liên hệ từ số đo, chưa chứng minh mọi va chạm có cùng nguyên nhân.

## 3. TN B: look-ahead × bề rộng hành lang

Seed tuning, đường tâm hành lang, `v_ref=0,6 m/s`. Mỗi ô là số lượt tới đích trên 5. Cột cuối là look-ahead chọn trên tuning và kết quả eval.

| W (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | Chọn (m) | Eval |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 | 5/5 |
| 1,0 | 5 | 5 | 5 | 5 | 2 | 0 | 0 | 0,8 | 5/5 |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 3 | 0 | 1,0 | 5/5 |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 3 | 1,2 | 5/5 |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 |

Ranh giới 5/5 trên lưới này xấp xỉ **`l_d ≤ W − 0,2 m`** đến W = 1,4 m. Ở góc cua, đoạn nối robot tới điểm nhìn trước cắt vào phía trong; khoảng hở cho tâm robot chỉ là `W/2 − 0,2 m`, bằng 0,1 m khi W = 0,6 m và 0,5 m khi W = 1,4 m. Vì vậy cùng mức cắt góc có thể va chạm ở hành lang hẹp mà vẫn an toàn ở hành lang rộng. Quy tắc chọn ưu tiên 5/5 rồi thời gian nên `l_d` được chọn tăng từ 0,4 lên 1,2 m khi W tăng; W = 1,6 m chọn 1,2 thay vì 1,4 m vì nhanh hơn trong các lượt thành công.

Quan hệ trên có thể sai khi tốc độ hoặc góc cua đổi: gia tốc góc bị giới hạn, nên đường đi thực có thể cắt góc khác. Cần quét thêm tốc độ và góc cua, rồi so ranh giới thành công.

## 4. Giới hạn

1. Đây là mô phỏng robot vi sai 2D với bản đồ lý tưởng, không suy ra trực tiếp cho robot thật.
2. TN B chỉ thử `v_ref=0,6 m/s`, sáu bề rộng và bảy look-ahead rời rạc; ranh giới chỉ là gần đúng trên lưới đó.
3. Mỗi cấu hình dùng 5 seed tuning và cấu hình được chọn dùng 5 seed eval; các tỷ lệ 5/5 chưa bảo đảm ổn định trên nhiều phòng hoặc nhiễu cảm biến.

Diffusion planner vẫn tạo đường hoặc waypoint cho controller bám, nên TN B về cắt góc trên đường tâm có thể còn liên quan. TN A có thể thay đổi vì độ cong, khoảng hở và tính liên tục của đường do planner mới tạo ra khác A*/RRT*. Cần giữ nguyên controller và seed, thay riêng planner rồi đo lại.

## Ghi nhận hỗ trợ

Sử dụng OpenAI Codex để hỗ trợ viết mã TODO, chạy thí nghiệm và soạn báo cáo; các dự đoán và số đo được ghi trong tệp kết quả do mã chạy sinh ra.
