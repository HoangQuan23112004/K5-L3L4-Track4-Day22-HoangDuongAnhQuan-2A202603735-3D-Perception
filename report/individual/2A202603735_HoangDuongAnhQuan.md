# Báo cáo Day 22 · Nhánh Robot · Nhận thức 3D

Họ tên: Hoàng Dương Anh Quân  ·  MSSV: 2A202603735  ·  Ngày: 08/12/2026

Số liệu lấy từ `src/robot/results.json`, `src/robot/results/*.csv`, `src/robot/results/ground_choice.json` và các tệp kết quả Bonus A. Phép chiếu ngược/xuôi đạt sai số round-trip lớn nhất `0.0000 m` trên 69.870 pixel hợp lệ (seed 0, ảnh `240 × 320`, `f = 207.846 px`).

## 1. Depth và median scaling

| predictor `noisy` | AbsRel | RMSE (m) | δ1 | scale |
|---|---|---|---|---|
| none | 0.2000 | 1.1610 | 0.4993 | 1.0000 |
| median | 0.0419 | 0.2994 | 1.0000 | 1.2671 |

Sai số 3D sau căn chỉnh: `xyz_median_m` = 0.1503 m, `xyz_p95_m` = 0.6909 m (predictor `noisy`, 69.870 pixel hợp lệ).

- **Độ lớn sai số 3D ở phân vị 95 %:** Với `xyz_p95_m = 0.6909 m`, 95 % số điểm 3D tái tạo từ depth có sai số Euclidean không vượt quá `0.691 m` (~69 cm), trong khi sai số trung vị là `0.150 m` (~15 cm). Đuôi p95 lớn gấp ~4,6 lần trung vị vì sai số depth tỉ lệ với khoảng cách `z` và còn bị khuếch đại bởi độ dài tia `‖((u − cx)/fx, (v − cy)/fy, 1)‖` ở rìa ảnh cũng như tại mép vật thể xa.
- **Vì sao phải nhân median khi chấm (giao thức KITTI / monodepth2):** Predictor `noisy` có sai lệch thang đo toàn cục (×0,8) nên khi chấm trực tiếp (`none`), AbsRel là `0.2000` và δ1 chỉ còn `0.4993`. Khi nhân `scale = median(gt)/median(pred) = 1.2671` (xấp xỉ `1/0.8 = 1.25`), sai lệch thang đo toàn cục được triệt tiêu, AbsRel giảm mạnh từ `0.2000` xuống `0.0419`, RMSE giảm từ `1.1610 m` xuống `0.2994 m`, và δ1 tăng lên `1.0000` (`0.999971`). Phép nhân median giúp tách biệt **độ chính xác hình dạng tương đối** của mô hình khỏi **sai lệch tỉ lệ tuyệt đối** của camera đơn.
- **Vì sao số sau median scaling không phản ánh độ chính xác khi chạy thật:** Median scaling sử dụng **toàn bộ ảnh ground truth (GT)** của chính khung hình đang đánh giá để tính hệ số `scale` cho từng ảnh — đây là thông tin oracle không hề tồn tại trên robot ngoài thực tế. Khi triển khai thật mà không có nguồn đo khoảng cách tuyệt đối (LiDAR, ToF, stereo hay cảm biến độ cao cố định đã hiệu chuẩn), robot sẽ gánh sai số thang đo thật gần với hàng `none` (AbsRel `0.2000`, RMSE `1.1610 m`), dễ gây ước lượng khoảng cách va chạm sai lệch nghiêm trọng.

## 2. Mô hình tương đối và điểm thưa

| predictor `relative` | AbsRel | δ1 |
|---|---|---|
| none | 0.7454 | 0.0000 |
| median | 0.1222 | 0.9434 |
| lsq_depth | 0.0786 | 0.9241 |
| lsq_disparity | 0.0397 | 1.0000 |

- **Vì sao `lsq_disparity` tốt hơn hẳn:** Predictor `relative` sinh đầu ra theo quy ước inverse depth (disparity) dạng `d = a / z + b` (với `a, b` chưa biết, tương tự Depth Anything V2 bản relative hoặc MiDaS được huấn luyện bằng scale-and-shift invariant loss trên inverse depth). Vì có cả hệ số nhân `a` lẫn độ dời `b ≠ 0`, hàm nghịch đảo `1 / (s·d + t)` là **phi tuyến** đối với `z`:
  - Hàng `none` nghịch đảo trực tiếp `1/d` không căn chỉnh nên sai hoàn toàn (AbsRel `0.7454`, δ1 `0.0000`).
  - Hàng `median` chỉ nhân một hệ số tỉ lệ trên depth nên không khử được độ dời `b`, để lại sai số hệ thống đáng kể (AbsRel `0.1222`, RMSE `0.8510 m`).
  - Hàng `lsq_depth` khớp tuyến tính `s·(1/d) + t ≈ z` trên không gian depth, nhưng `1/(a/z + b)` không phải là hàm tuyến tính theo `z`, nên vẫn sai hệ thống (AbsRel `0.0786`, δ1 `0.9241`).
  - Hàng `lsq_disparity` khớp bình phương tối thiểu đúng không gian sinh dữ liệu `s·d + t ≈ 1/z` rồi lấy `ẑ = 1/(s·d + t)`, thu được `scale = 0.3297 ≈ 1/3`, `shift = -0.0635 ≈ -0.2/3`, đưa AbsRel xuống `0.0397`, δ1 lên `1.0000` (`0.999971`) và `xyz_p95_m = 0.6856 m` — gần sát giới hạn nhiễu 5 % của cảm biến.
- **Mô hình metric cần căn chỉnh thế nào:** Mô hình metric (như Depth Anything V2 Metric Indoor) đã dự đoán trực tiếp độ sâu theo mét mà không có thành phần shift phi tuyến trên inverse depth. Khi triển khai thực tế không có GT, ta phải đánh giá hàng `none` trước để biết sai số tuyệt đối thực sự; nếu chỉ có lệch thang đo toàn cục do khác miền dữ liệu (domain shift về tiêu cự/cảnh), chỉ cần căn tỉ lệ đơn (`median` hoặc một hệ số scale cố định học trên tập dev) thay vì khớp affine trên disparity.

**2b.** Căn chỉnh chỉ bằng điểm LiDAR thưa (`sparse_align`, predictor `relative`, trung bình trên seed 0–4):

| căn bằng | % pixel | AbsRel | xyz_p95 (m) |
|---|---|---|---|
| gt_dense | 90.98 % | 0.0397 | 0.6929 |
| sparse, mỗi 6 hàng | 7.54 % | 0.0397 | 0.6933 |
| sparse, mỗi 12 hàng | 3.76 % | 0.0398 | 0.6946 |
| sparse, mỗi 24 hàng | 1.88 % | 0.0399 | 0.6944 |

- **Mật độ thấp nhất chấp nhận được:** Trong thí nghiệm này, ngay cả ở mức thưa nhất là **mỗi 24 hàng (`1.88 %` pixel, tương đương ~1.440 điểm neo/khung)**, sai số chỉ tăng cực nhỏ từ `AbsRel = 0.0397` lên `0.0399` (+0,0002) và `xyz_p95` gần như không đổi (`0.6929 m` → `0.6944 m`). Vì bài toán ước lượng chỉ có đúng 2 tham số toàn cục `(s, t)`, `1.88 %` pixel đã thừa độ dư để hồi quy ổn định trên mô hình giả lập.
- **Vì sao kết luận này có thể không giữ trên dữ liệu thật:**
  1. Trong giả lập, nhiễu 5 % độc lập đồng nhất từng pixel (i.i.d. Gaussian) và quan hệ `a/z + b` hoàn toàn chính xác trên toàn ảnh. Trên dữ liệu thật, sai số của mô hình depth đơn ảnh có **tương quan không gian** và **phi tuyến cục bộ** theo từng vật thể/vùng tối.
  2. Điểm LiDAR thật phân bố không đều (tập trung ở vài vòng quét ngang hẹp, thiếu ở vùng rất gần/rất cao), kèm lỗi đồng bộ thời gian, lệch extrinsic camera–LiDAR và outlier ở biên vật thể (foreground/background bleeding). Khi chỉ còn `~1–2 %` điểm tập trung trong một dải độ sâu hẹp, ước lượng OLS `(s, t)` rất dễ bị kéo lệch mạnh nếu không dùng ước lượng bền vững (RANSAC/Huber).

## 3. Ngưỡng mặt đường

Trung bình trên 5 khung tuning (seed 0–4) từ `results/sweep.csv`:

| threshold | ground_recall | object_points_lost | low_obstacle_points_lost |
|---|---|---|---|
| 0.1 | 0.9665 | 0.0270 | 0.2286 |
| 0.15 | 0.9883 | 0.0505 | 0.4390 |
| 0.2 | 0.9957 | 0.0759 | 0.5866 |
| 0.3 | 0.9999 | 0.1291 | 0.9798 |

- **Nhận xét đánh đổi:** Khi tăng `threshold` của RANSAC từ `0.10 m` lên `0.30 m`:
  - `ground_recall` tăng từ `0.9665` lên `0.9999` vì dải dung sai dày hơn ôm trọn cả độ cong và độ dốc nhẹ của mặt đường, giảm mạnh số cụm mặt đường sót lại gây false positive (số box/khung ở `eps = 0.6` giảm từ `82.2` xuống `16.4`).
  - Tuy nhiên, cái giá phải trả rất lớn: `object_points_lost` tăng gần 5 lần (`0.0270` → `0.1291`, mất phần chân người và gầm xe), và đặc biệt `low_obstacle_points_lost` tăng vọt từ `0.2286` (22,9 %) lên tới `0.9798` (**98,0 %** ở `threshold = 0.30 m`). Lý do hình học trực tiếp là chướng ngại vật thấp trong cảnh chỉ cao `0.20–0.35 m`: khi mặt phẳng RANSAC lấy dung sai `±0.30 m`, hầu như toàn bộ điểm của vật cản thấp bị "nuốt" vào nhãn mặt đường và bị xóa sổ trước khi gom cụm.
- **Ngưỡng chấp nhận được cho robot phải tránh vật thấp:** Ngưỡng `threshold = 0.30 m` hoàn toàn không chấp nhận được vì xóa tới `98,0 %` điểm vật cản thấp. Với robot phải tránh vật thấp cao `0.20–0.35 m`, ngưỡng an toàn nên giữ ở **`threshold = 0.15 m`** (nếu ưu tiên tối đa khả năng giữ vật thấp, giữ lại ~56,1 % điểm vật thấp và chỉ mất 5,1 % điểm vật thể) hoặc tối đa **`threshold = 0.20 m`** (cân bằng giữa loại 99,6 % mặt đường để giảm FP xuống gần một nửa, trong khi vẫn giữ lại ~41,3 % điểm vật cản thấp so với chỉ 2,0 % ở `0.30 m`). Để đạt cả hai mục tiêu tốt hơn nữa, cần thay mặt phẳng toàn cục đơn bằng mô hình mặt đường phân vùng cục bộ (như Patchwork++).

## 4. DBSCAN và box

- **Số box mỗi khung so với số box nhãn:** Trên tập giữ lại (seed 5–9), trung bình mỗi khung có `9.2` box nhãn (chỉ gồm ô tô và người đi bộ). Với cấu hình mặc định (`threshold = 0.15, eps = 0.6`), pipeline sinh trung bình `38.2` box/khung (gấp ~4,2 lần số box nhãn), dẫn tới recall cao (`0.8043`) nhưng precision rất thấp (`0.1937`). Ngay cả với cấu hình chọn (`threshold = 0.20, eps = 0.8`), vẫn có `20.8` box/khung so với `9.2` box nhãn (`precision = 0.3558`). Nguyên nhân chính gồm:
  1. Pipeline gom cụm phi ngữ nghĩa (class-agnostic) nên mọi vật thể nền không có nhãn trong tập đánh giá — gồm cột, bức tường dài (thường bị tách thành nhiều cụm dọc theo khoảng cách) và chướng ngại thấp — đều tạo ra box và bị chấm là false positive.
  2. Điểm mặt đường còn sót khi `threshold` nhỏ (`0.10–0.15 m`) tạo thêm rất nhiều cụm giả rải rác (ở `threshold = 0.10, eps = 0.6` trên seed 0–4 lên tới `82.2` box/khung).
  3. Một số vật thể lớn bị tách thành nhiều cụm nhỏ khi có khoảng trống tia quét hoặc bị khuất một phần. Ngoài ra, `mean_iou` chỉ khoảng `0.485–0.491` vì box thẳng trục (axis-aligned, `yaw = 0`) bao quanh xe xoay góc và chỉ nhìn thấy mặt chữ L sẽ thừa diện tích góc trống so với box nhãn xoay.
- **Khi nào DBSCAN gộp hoặc tách vật:**
  - **Tách một vật (over-segmentation):** Xảy ra khi `eps` nhỏ hơn khoảng cách giữa các điểm lân cận trên cùng một vật — phổ biến ở vật thể xa (khoảng cách giữa các vòng tia LiDAR giãn rộng), hoặc khi một phần vật bị khuất tạo khe hở `> eps`. Thực nghiệm trên seed 0–4 minh chứng rõ: ở mọi `threshold`, giảm `eps` từ `0.6` xuống `0.4` làm Recall tụt từ `0.7105` xuống `0.6316` do tách/loại mất cụm ở xa.
  - **Gộp hai vật (under-segmentation):** Xảy ra khi `eps` lớn hơn khoảng hở thực tế giữa hai vật đứng gần nhau (ví dụ người đi bộ đứng sát xe hoặc hai xe đỗ gần `< 0.8 m`), hoặc khi điểm mặt đường sót lại đóng vai trò "cầu nối" nối hai cụm vật thể thành một box khổng lồ sai IoU.
- **`eps` nên thay đổi theo khoảng cách thế nào:** Với LiDAR quay có độ phân giải góc phương vị `Δθ` và góc ngẩng `Δφ` cố định, khoảng cách không gian giữa hai tia kế tiếp tăng tỉ lệ thuận với tầm xa `r` (cỡ `r·Δθ` theo phương ngang và `r·Δφ / sin(α)` theo phương dọc). Do đó, một `eps` hằng số không thể tối ưu cho mọi cự ly: `eps` nên **tăng tuyến tính (hoặc từng bậc theo vùng cự ly) tỉ lệ với khoảng cách `r`**, ví dụ `eps(r) = max(eps_min, k · r)` (nhỏ hơn ở gần để tránh gộp người/xe gần nhau, lớn hơn ở xa để không tách rời các vòng tia thưa của cùng một ô tô).

## 5. Stereo và ảnh thật

Cấu hình SGBM chọn trên seed tuning 0–4 (tiêu chí `xyz_p95_m` nhỏ nhất với độ phủ `≥ 0.8`): **`numDisparities = 32`, `blockSize = 7`** (`focal_px = 207.846 px`, `baseline = 0.12 m`, độ sâu tối thiểu đo được `z_min = f·B/32 = 0.7794 m`; trên seed 0–4 đạt độ phủ `0.8922`, AbsRel `0.0435`, `xyz_p95 = 0.6845 m`).

| SGBM (chọn trên seed 0–4) | numDisparities | blockSize | độ phủ | AbsRel | xyz_p95 (m) |
|---|---|---|---|---|---|
| seed 5–9, có kết cấu | 32 | 7 | 0.8935 | 0.0428 | 0.6708 |
| seed 5–9, không kết cấu | 32 | 7 | 0.7721 | 0.2884 | 4.7306 |

| TUM (8 khung, 320×240) | 1 % | 5 % | 10 % |
|---|---|---|---|
| nearest: RMSE / xyz_p95 | 0.1453 / 0.1414 | 0.0922 / 0.0539 | 0.0718 / 0.0329 |
| linear: RMSE / xyz_p95 | 0.1268 / 0.2621 | 0.0811 / 0.1179 | 0.0639 / 0.0718 |

- **Vì sao ảnh không kết cấu hỏng hoàn toàn ở SGBM:** Stereo block matching tìm độ lệch ngang `d` bằng cách so sánh cường độ khối pixel `7 × 7` dọc theo hàng ảnh trái và phải. Khi bề mặt phẳng đồng màu (`texture = False`), hàng loạt pixel trên cùng một hàng có giá trị khối giống hệt nhau nên hàm chi phí khớp phẳng (mơ hồ), vượt quá kiểm tra `uniquenessRatio` (làm độ phủ tụt từ `0.8935` xuống `0.7721`) hoặc khớp sai sang vị trí ngẫu nhiên làm sai số nổ tung (`AbsRel` từ `0.0428` lên `0.2884`, `xyz_p95` từ `0.6708 m` vọt lên `4.7306 m`).
- **Vì sao RMSE và `xyz_p95` xếp hạng `nearest` / `linear` ngược nhau trên TUM, và robot nên tin chỉ số nào:**
  - Trên các bề mặt trơn liên tục (bàn, tường, màn hình — chiếm đa số diện tích ảnh), nội suy `linear` tái tạo mặt phẳng nghiêng chính xác hơn dạng bậc thang của `nearest`, nên `xyz_median_m` của `linear` thấp hơn (`0.0023 m` vs `0.0036 m` ở 10 %) và **RMSE toàn cục của `linear` luôn thấp hơn** (`0.0639 m` vs `0.0718 m` ở 10 %; `0.1268 m` vs `0.1453 m` ở 1 %).
  - Ngược lại, **tại biên nhảy độ sâu (depth discontinuity)** giữa vật thể tiền cảnh và hậu cảnh, `linear` nội suy tuyến tính tạo ra một dải "điểm bay" (flying pixels) lơ lửng giữa hai khoảng cách, kéo đuôi sai số **`xyz_p95` của `linear` cao gần gấp đôi `nearest`** ở mọi mật độ (`0.2621 m` vs `0.1414 m` ở 1 %; `0.1179 m` vs `0.0539 m` ở 5 %; `0.0718 m` vs `0.0329 m` ở 10 %).
  - **Robot nên tin `xyz_p95` (kết hợp kiểm tra điểm bay ở biên) hơn RMSE đơn thuần:** Trong lập kế hoạch quỹ đạo và tránh va chạm, một vài điểm bay ở đuôi p95 nằm chắn giữa không gian trống có thể tạo vật cản ảo gây phanh gấp, hoặc làm lệch mép vật cản thật gây va quẹt; trong khi sai số vài milimét ở giữa mặt tường phẳng (cái mà RMSE ưu tiên) ít ảnh hưởng tới an toàn hơn nhiều.

## 6. Đề xuất và rủi ro

| Thiết lập | threshold | eps | P | R | F1 | low lost |
|---|---|---|---|---|---|---|
| mặc định, seed 5–9 | 0.15 | 0.6 | 0.1937 | 0.8043 | 0.3122 | 0.4547 |
| chọn trên seed 0–4, báo trên seed 5–9 | 0.2 | 0.8 | 0.3558 | 0.8043 | 0.4933 | 0.6321 |

*(Đối chiếu bổ sung trên tập giữ lại từ `results.json`: cấu hình F1 cao nhất thuần túy trên seed 0–4 là `threshold = 0.3, eps = 0.8` cho `P = 0.4933, R = 0.8043, F1 = 0.6116`, nhưng `low_obstacle_points_lost = 0.9237` — mất 92,4 % điểm vật cản thấp.)*

- **Lý do chọn `threshold = 0.2, eps = 0.8` trên seed 0–4 (kết quả lưu ở `results/ground_choice.json`):**
  1. Trên tập tuning seed 0–4, dù `threshold = 0.3, eps = 0.8` đạt F1 cao nhất (`0.5045`), nó xóa tới `97,98 %` điểm chướng ngại thấp (`low_obstacle_points_lost = 0.9798`), khiến robot gần như mù hoàn toàn với vật cản thấp trên đường đi.
  2. Trong tất cả các cấu hình **không xóa sổ vật cản thấp** (`threshold ≤ 0.2`), cặp **`threshold = 0.2, eps = 0.8`** đạt Recall cao nhất (`0.7368`, ngang bằng `0.3/0.8`), F1 cao nhất (`0.3333`, vượt xa mặc định `0.15/0.6` là `0.2186`), `ground_recall = 0.9957`, giảm số box/khung từ `41.8` xuống `26.0`, đồng thời vẫn giữ lại ~41,3 % điểm vật cản thấp (`low_obstacle_points_lost = 0.5866`).
  3. Khi đánh giá độc lập trên tập giữ lại seed 5–9 (`results/ground_choice.json`), cấu hình chọn nâng Precision từ `0.1937` lên `0.3558`, nâng F1 từ `0.3122` lên `0.4933` (+0,1811), giữ nguyên Recall ở `0.8043`, `mean_iou = 0.4911`, giảm box/khung từ `38.2` xuống `20.8`, và vẫn giữ lại ~36,8 % điểm vật cản thấp (`low_obstacle_points_lost = 0.6321` so với `0.9237` của `0.3/0.8`).
- **Rủi ro lớn còn lại khi chuyển sang dữ liệu thật (KITTI / VinFast / môi trường thực tế):**
  1. **Mặt đường phi phẳng (dốc gãy, ổ gà, vỉa hè, gờ giảm tốc):** Một mặt phẳng RANSAC toàn cục duy nhất không thể khớp đồng thời nhiều độ dốc cục bộ; tại vùng mặt đường cong lên/xuống, hoặc mặt đường bị nhận nhầm thành vật cản giả, hoặc vật thấp/lề đường bị xóa nhầm. Cần nâng cấp sang phân vùng mặt đất cục bộ (như Patchwork++).
  2. **Box thẳng trục (`yaw = 0`) và thiếu phân loại ngữ nghĩa:** Pipeline vẫn tạo nhiều FP trên tường/cột/cây ven đường (`20.8` box vs `9.2` nhãn) và làm méo kích thước xe xoay góc; ngoài ra trong thực tế, người đi bộ đứng gần xe hoặc đám đông rất dễ bị gộp cụm bởi `eps = 0.8 m` cố định.

## Bonus (nếu làm)

**Bonus A — Đánh giá Depth Anything V2 (Relative và Metric-Indoor) trên ảnh MuJoCo và ảnh RGB-D thật TUM** (kết quả lưu tại `src/robot/results/depth_hf.json`, `src/robot/results/depth_hf_metric.json`, `src/robot/results/tum_hf.csv`, `src/robot/results/tum_hf.json`):

### A1. So sánh trên ảnh render MuJoCo (seed 0, 69.870 pixel hợp lệ)

| Mô hình | align | AbsRel | RMSE (m) | δ1 | scale | xyz_p95 (m) sau lsq |
|---|---|---|---|---|---|---|
| `Depth-Anything-V2-Small-hf` (relative) | none | 1.0686 | 13.0522 | 0.0417 | 1.0000 | — |
| `Depth-Anything-V2-Small-hf` (relative) | median | 2.3095 | 34.4777 | 0.2754 | 5.4278 | — |
| `Depth-Anything-V2-Small-hf` (relative) | lsq_depth | 0.7322 | 2.7266 | 0.2227 | 0.0000 | — |
| `Depth-Anything-V2-Small-hf` (relative) | lsq_disparity | **0.0661** | **0.4375** | **0.9979** | 0.0881 | **0.9939** (`xyz_median` 0.2910) |
| `Depth-Anything-V2-Metric-Indoor-Small-hf` | none | 0.2487 | 1.0610 | 0.4349 | 1.0000 | — |
| `Depth-Anything-V2-Metric-Indoor-Small-hf` | median | **0.1267** | 1.1109 | 0.7058 | 0.7534 | — |
| `Depth-Anything-V2-Metric-Indoor-Small-hf` | lsq_depth | 0.1394 | **0.6601** | **0.8834** | 1.0015 | **1.1021** (`xyz_median` 0.6136) |
| `Depth-Anything-V2-Metric-Indoor-Small-hf` | lsq_disparity | 0.1625 | 1.2784 | 0.6777 | 1.0979 | — |

- **Giải thích khác biệt giữa bản Relative, bản Metric-Indoor và các predictor giả lập:**
  1. **Relative (`Depth-Anything-V2-Small-hf`)** dự đoán inverse depth bất biến affine (có cả scale lẫn shift ẩn). Do đó, khi đánh giá trực tiếp (`none`, AbsRel `1.0686`), nhân `median` (AbsRel `2.3095`, RMSE `34.48 m` vì giá trị disparity rất nhỏ gần 0 bị khuếch đại khi nghịch đảo) hay khớp `lsq_depth` (`0.7322`), sai số đều hỏng hoàn toàn. Chỉ khi khớp đúng không gian `lsq_disparity`, mô hình đạt `AbsRel = 0.0661`, `δ1 = 0.9979`, `xyz_p95 = 0.9939 m` — sát với bản `relative` giả lập về mặt cấu trúc toán học nhưng còn sai số thực ~6,6 % do ảnh render MuJoCo là hình khối phẳng thiếu kết cấu tự nhiên (domain gap so với dữ liệu thật).
  2. **Metric-Indoor (`Depth-Anything-V2-Metric-Indoor-Small-hf`)** dự đoán trực tiếp độ sâu theo mét nên hàng `none` đã có ý nghĩa vật lý (`AbsRel = 0.2487`, `RMSE = 1.061 m`), tuy nhiên trên cảnh MuJoCo tổng hợp màu phẳng không kết cấu (khác xa bộ huấn luyện Hypersim), mô hình bị lệch thang đo khoảng ×1,33 (`scale median = 0.7534`) và có sai số hình học cục bộ lớn hơn bản relative sau khi căn (`lsq_depth` RMSE `0.660 m`, `δ1 = 0.8834`, `xyz_p95 = 1.1021 m`). Đặc biệt, `lsq_disparity` (`AbsRel = 0.1625`) **kém hơn** `median` (`0.1267`) và `lsq_depth` (`0.1394`), kiểm chứng đúng nhận định ở Câu 2 rằng mô hình metric không nên căn trong không gian disparity. Lưu ý: ảnh MuJoCo không kết cấu không phải đánh giá công bằng cho mô hình học sâu thật.

### A2. Căn chỉnh `Depth-Anything-V2-Small-hf` bằng điểm thưa trên ảnh TUM thật (`tum_hf.csv`)

| Mật độ điểm thưa | Phương pháp | AbsRel | RMSE (m) | δ1 | xyz_median (m) | xyz_p95 (m) |
|---|---|---|---|---|---|---|
| 1 % | `nearest` | 0.0281 | 0.1453 | 0.9790 | 0.0118 | 0.1414 |
| 1 % | `linear` | 0.0302 | 0.1268 | 0.9726 | 0.0066 | 0.2621 |
| 1 % | `hf_sparse_aligned` | 0.0399 | 0.1328 | **0.9839** | 0.0287 | 0.2806 |
| 5 % | `nearest` | 0.0126 | 0.0922 | 0.9917 | 0.0051 | 0.0539 |
| 5 % | `linear` | 0.0146 | 0.0811 | 0.9897 | 0.0029 | 0.1179 |
| 5 % | `hf_sparse_aligned` | 0.0399 | 0.1336 | 0.9826 | 0.0282 | 0.2824 |
| 10 % | `nearest` | **0.0088** | 0.0718 | **0.9949** | 0.0036 | **0.0329** |
| 10 % | `linear` | 0.0102 | **0.0639** | 0.9937 | **0.0023** | 0.0718 |
| 10 % | `hf_sparse_aligned` | 0.0399 | 0.1346 | 0.9820 | 0.0279 | 0.2867 |

- **Nhận xét:** Ở mức cực thưa **1 %**, `hf_sparse_aligned` đạt `δ1 = 0.9839` (cao hơn cả `nearest` `0.9790` và `linear` `0.9726`) và `RMSE = 0.1328 m` (tốt hơn `nearest` `0.1453 m`) nhờ mô hình đơn ảnh giữ được cấu trúc toàn cục của cảnh vật. Tuy nhiên, khi tăng mật độ lên **5 %** và **10 %**, `hf_sparse_aligned` **bão hòa quanh `AbsRel ≈ 0.0399`, `xyz_p95 ≈ 0.281–0.287 m`** vì chỉ fit 2 tham số toàn cục `(s, t)` — không thể sửa sai số phi tuyến cục bộ của mạng đơn ảnh. Ngược lại, nội suy trực tiếp `nearest`/`linear` tận dụng trực tiếp từng điểm đo Kinect cục bộ nên giảm mạnh `xyz_p95` xuống `0.0329 m` (`nearest`, 10 %). Điều này chỉ ra rằng với mật độ điểm thưa trung bình trở lên, cần **hiệu chỉnh sai số cục bộ (residual completion)** hoặc hợp nhất thích nghi theo vùng thay vì chỉ fit affine toàn cục.

## Dùng AI

- Dùng AI coding assistant hỗ trợ kiểm tra lại công thức hình học (chiếu z-buffer, least-squares trong không gian disparity, RANSAC + SVD refit), rà soát biên điều kiện test, kiểm tra định dạng số liệu đối chiếu từ `results.json`/`results/*.csv`. Toàn bộ mã nguồn TODO 1–9 và các lập luận kỹ thuật đều được hiểu và kiểm chứng trực tiếp bằng `tests/test_todos.py` và `verify.py --rerun`.
