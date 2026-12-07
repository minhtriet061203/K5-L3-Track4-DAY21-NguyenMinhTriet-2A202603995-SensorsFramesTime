# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Do sai extrinsics giữa LiDAR và camera (LiDAR lắp bị xoay lệch một góc nhỏ quanh trục đứng và/hoặc lệch ngang vài cm so với giá trị trong calib). Lúc đứng yên thì độ trễ thời gian không gây lệch, nên phần lệch còn lại chỉ có thể đến từ hình học. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Do lệch thời gian τ giữa timestamp LiDAR và thời điểm đo thật: điểm được gán sai thời điểm nên bị chiếu bằng pose của robot ở thời điểm khác, làm cọc dịch theo hướng chuyển động. Ngoài ra còn méo trong một vòng quét do robot di chuyển khi đang quét. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến d: Δu ≈ fx·d/Z, giảm theo 1/Z (vật xa thì lệch ít). Lệch xoay θ cho Δu ≈ fx·tanθ, gần như không đổi theo khoảng cách. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch do τ: độ dịch ≈ v·τ, tăng tuyến tính theo vận tốc (1,5 m/s lệch gấp khoảng 2 lần 0,75 m/s). Lệch extrinsics không phụ thuộc vận tốc. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 quay tại chỗ: khi quay, mọi cọc quét ngang ảnh rất nhanh (độ dịch ≈ ω·τ·khoảng cách, tạo pixel dịch lớn ở mọi khoảng cách), nên τ ảnh hưởng mạnh nhất. S0 không đo được τ; S2 đo được nhưng kém chính xác hơn S1. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder (odometry bánh xe): sai số tăng gần tuyến tính theo quãng đường. IMU có bias gia tốc nên tích phân hai lần cho sai số tăng theo t², sau 30 s rất lớn. Giữ mẫu GNSS cuối thì sai bằng toàn bộ quãng đường robot đã đi. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 29,99 | 2 khoảng: t = 3,107 s (66,5 ms) và t = 17,140 s (66,5 ms), mỗi khoảng mất 1 khung | — |
| LiDAR | 10,00 | không có | 94,4 |
| odom | 100,0 | không có | 9,9 |
| GNSS | 10,0 | 1 khoảng: t = 11,95 s, dài 3,10 s (đi dưới mái che) | 2051,7 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 19,05, encoder 0,52, giữ mẫu GNSS cuối 45,0.

Vì sao sai số vị trí của IMU tăng theo t²: gia tốc đo được có bias b gần như không đổi. Tích phân lần 1 cho sai số vận tốc b·t, tích phân lần 2 cho sai số vị trí ½·b·t². Vì vậy thời gian gấp đôi thì sai số gấp bốn (test CP1 kiểm Δp(60 s)/Δp(30 s) = 4). Gyro cũng trôi tương tự nhưng bậc 1: bias ước lượng 0,0103 rad/s khi đứng yên, ngoại suy 60 s cho trôi yaw ≈ 35,3°.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 21,6–25,4 px (Δu âm ở cả 5 cọc, Δv ≈ 0) | Sai extrinsics ᴮT_L: LiDAR lắp xoay lệch quanh trục z và lệch ngang theo trục y của {B} | Ở S0 (đứng yên) fit Δu = a + b/Z trên 5 cọc ở Z = 5,7–29,8 m: a ≠ 0 là lệch xoay, b ≠ 0 là lệch tịnh tiến. Fit ra a = −20,7 px, b = −26,7 px·m nên có cả hai (kind = both) | θ = −1,478°, d = −2,20 cm; RMS tái chiếu trước/sau khi sửa: 22,87 / 0,07 px | Quét lưới thô rồi mịn (θ, d) quanh nghiệm fit, cực tiểu RMS pixel ở S0; ghi ᴮT_L mới = rot_z(θ)·R_cũ, t_cũ + (0, d, 0) | `calib.T_B_L` → `results/calib_corrected.json` (giữ nguyên ᴮT_C) |
| Khi chạy: lệch 0,199 m ở S1 (1,5 m/s) và 0,100 m ở S2 (0,75 m/s) theo hướng chạy | Timestamp LiDAR lệch τ so với thời điểm đo thật, nên điểm bị đưa sang {W} bằng pose sai thời điểm | So độ dịch theo vận tốc: tỉ số S1/S2 = 1,99 ≈ 2 = tỉ số vận tốc, nên lệch tỉ lệ với v (do thời gian, không phải hình học). Quét τ, cực tiểu tổng rms²·n trên S1–S3 | τ = 133,25 ms; độ dịch ở S1/S2 = 0,199 / 0,100 m (tỉ số 1,99); τ suy từ độ dịch: 132,9 ms (S1), 133,7 ms (S2) | Trừ τ khỏi timestamp LiDAR (t_đo = scan_stamp − τ + t_rel), nội suy pose theo t_đo, rồi deskew từng vòng quét | Bước gán timestamp của driver LiDAR / bước đồng bộ thời gian trong pipeline (`timing`) |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Phép chiếu chỉ dùng tích ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L. Cùng một ᶜT_L có thể tạo ra từ vô số cặp (ᴮT_L, ᴮT_C): nếu cả hai cảm biến cùng lệch một phép biến đổi so với {B} thì ảnh chiếu không đổi. Dữ liệu camera–LiDAR chỉ ràng buộc vị trí tương đối giữa hai cảm biến. Muốn tách được phải có thêm nguồn tham chiếu với {B} (ví dụ odometry khi quay để hiệu chuẩn hand-eye, hoặc đo cơ khí). Vì vậy lab quy ước giữ ᴮT_C và sửa ᴮT_L.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Lỗi do τ có độ lớn bằng chuyển động của robot trong khoảng τ. Ở S0 robot đứng yên nên pose ở mọi thời điểm như nhau: `curves.S0` gần như phẳng (0,82–0,92 px trên toàn dải τ), không cho thông tin về τ. Ở S2 (0,75 m/s) dịch v·τ chỉ vài cm, và với cọc xa thì đổi ra pixel rất nhỏ: `curves.S2` chỉ dao động 1,03–1,80 px, đáy rất thoải. S1 nhanh gấp đôi nên đáy rõ hơn (1,1 đến 16,8 px). Ở S3 quay 90°/s, sai τ làm hướng nhìn lệch ω·τ cho mọi cọc, tức dịch ngang cỡ f·ω·τ pixel bất kể khoảng cách: `curves.S3` từ 1,66 px ở đáy lên tới 311,7 px, và chỉ cần lệch ±20 ms đã lên khoảng 32 px. Vì vậy đáy nhọn nhất. Cực tiểu của S1, S2, S3 nằm ở 134–138 ms, khớp τ = 133,25 ms.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Có thể tìm extrinsics tương đối ᶜT_L (θ, d), bias gyro/IMU khi đứng yên, tần số và khoảng mất mẫu của các luồng. Không tìm được τ (cost phẳng) và không tách được ᴮT_L với ᴮT_C. Muốn hiệu chuẩn lại sau va chạm, log cần có: một đoạn đứng yên trước cọc ở nhiều khoảng cách (cho θ, d), một đoạn quay tại chỗ (đo τ chính xác nhất, đồng thời giúp ràng buộc với {B}) và một đoạn chạy thẳng ở hai vận tốc khác nhau để kiểm chứng độ dịch tỉ lệ với v.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 150,25 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là 17,0 ms. Giải thích kết quả: với calib ban đầu, phép chiếu còn lệch hình học khoảng 22 px. Bộ tìm τ cố "mượn" chuyển động của robot để bù một phần lệch đó (nhất là ở S3, nơi lệch xoay θ trông giống hệt một lệch góc do quay ω·τ), nên τ bị kéo lệch thêm khoảng 17 ms. Do đó phải sửa extrinsics ở S0 trước rồi mới ước lượng τ: hai lỗi này bị trộn với nhau khi robot quay.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | "normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K (lỗi cài sẵn B1)"; (720, 400) cho (0,45; −0,3) thay vì (0,1; 0,05); test `backproject`/`ray` cũng fail | Lấy cx từ K[1,2] và cy từ K[0,2] (đảo chỗ). Với ảnh vuông thì cx = cy nên lỗi bị che | x = (u − K[0,2])/K[0,0], y = (v − K[1,2])/K[1,1] |
| B2 `frames.chain` | "chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước (lỗi cài sẵn B2)"; kéo theo test slide 36 fail | Vòng lặp nhân trái `out = T @ out` nên kết quả là C·B·A, ngược thứ tự | Nhân phải: `out = out @ T`, cho A @ B @ C |
| B3 `frames.R_B_from_C` | "(1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục (lỗi cài sẵn B3)" | Hàng 2 là [1, 0, 0] trong khi y_B = −x_C; ma trận có định thức −1 (phản xạ, không phải phép xoay) | Hàng 2 thành [−1, 0, 0]; kiểm det = +1 |
| B4 `timing.camera_time` | "ghép theo thời điểm đo, không theo lúc nhận (lỗi cài sẵn B4)"; `estimate_tau` báo "τ lệch quá 10 ms trên P1/P2" | Dùng `t_recv` (lúc driver nhận ảnh) thay cho `t_meas` (giữa phơi sáng), nên τ bị cộng thêm độ trễ truyền | Trả `cam["t_meas"]` |

## 6. Đối chiếu dự đoán

1. **Đúng.** Ở S0, Δu lệch 21,6–25,4 px dù robot đứng yên. Sửa riêng ᴮT_L (θ = −1,478°, d = −2,20 cm) đưa RMS từ 22,87 về 0,07 px, nên toàn bộ lệch khi đứng yên là do extrinsics. Đúng cả việc có cả xoay lẫn tịnh tiến (kind = both).
2. **Đúng.** Lệch khi chạy do τ = 133,25 ms. Sau khi bù τ, RMS ở S1 giảm từ 12,78 xuống 1,10 px, ở S3 từ 221,3 xuống 1,16 px, và độ dịch thế giới ở S1/S2 giảm từ 0,199/0,100 m về dưới 1 mm. Méo trong vòng quét có tồn tại nhưng là hiệu ứng phụ (xem mục 7).
3. **Đúng.** Δu giảm dần theo Z (−25,4 px ở 5,7 m về −21,6 px ở 29,8 m), tiệm cận hằng số a = −20,7 px (phần xoay), phần b/Z = −26,7/Z px giảm theo 1/Z (phần tịnh tiến).
4. **Đúng.** Tỉ số độ dịch S1/S2 = 1,99 ≈ tỉ số vận tốc 1,50/0,75. τ suy riêng từ từng đoạn (132,9 và 133,7 ms) gần như bằng nhau, nên độ dịch tỉ lệ tuyến tính với v.
5. **Đúng.** S3 cho đường cost nhọn nhất (tăng lên khoảng 32 px khi lệch τ ±20 ms, tối đa 311,7 px); S0 phẳng; S2 thoải nhất trong các đoạn chuyển động (1,03–1,80 px).
6. **Đúng.** Encoder sai 0,52 m, IMU 19,05 m, giữ mẫu GNSS cuối 45,0 m (bằng cả quãng đường). Trung bình IMU và encoder (9,79 m) còn tệ hơn chỉ dùng encoder, nên không nên trộn đều mà phải gán trọng số theo độ tin cậy.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,139 / 0,016 m (`results/cp5_deskew.json`, 32 vòng quét ở S3).

Deskew sửa được gì, không sửa được gì: deskew đưa từng điểm về pose của robot tại thời điểm đầu vòng quét, dựa vào thời điểm đo riêng của từng điểm (t0 + t_rel). Nhờ vậy nó sửa được méo trong phạm vi một vòng quét: tường bị cong hoặc gãy khi robot quay 90°/s nay thẳng lại, giảm khoảng 8,5 lần. Deskew không sửa được lệch giữa các vòng quét hay lệch giữa LiDAR và camera do τ sai (nếu dùng timestamp sai thì nội suy cũng sai), không sửa được extrinsics sai, và phụ thuộc hoàn toàn vào độ chính xác của odometry. Phần dư 1,6 cm còn lại là nhiễu đo và sai số nội suy pose.

## 8. Giới hạn

- Odometry được coi là pose chuẩn. Trên robot thật, odom trượt bánh và trôi, nên cả τ lẫn deskew sẽ kém chính xác hơn và phải ước lượng τ kết hợp với sai số pose.
- Mặt đất phẳng và chuyển động chỉ trong mặt phẳng (x, y, yaw). Robot thật có rung, nghiêng, pitch/roll khi phanh, nên extrinsics cần đủ 6 bậc tự do chứ không chỉ (θ, d).
- Cọc phản quang đứng yên và điểm LiDAR đã được phân đoạn sẵn. Thực tế phải tự phát hiện và ghép cặp vật thể (người đi bộ còn tự di chuyển), nên lệch đo được trộn thêm lỗi detector và chuyển động của vật.
- τ không đổi trong log mô phỏng. Thực tế độ trễ có thể dao động (jitter mạng, tải CPU), và đồng hồ các cảm biến có thể trôi so với nhau theo thời gian; cần đồng bộ phần cứng (PTP/trigger) hoặc ước lượng τ online.
- Intrinsics K và méo ống kính được coi là đúng. Nếu K sai thì một phần lỗi sẽ bị gán nhầm vào θ, d.

Vì vậy, kết luận "lệch khi đứng yên = extrinsics, lệch khi chạy = τ" vẫn đúng về mặt định tính, nhưng các con số θ, d, τ trên robot thật sẽ có sai số lớn hơn và cần nhiều đoạn log đa dạng hơn để kiểm chứng.