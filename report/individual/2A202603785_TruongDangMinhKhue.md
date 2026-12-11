# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: Truong Dang Minh Khue
- MSSV: 2A202603785
- Repo: https://github.com/mKhaiTruong/K5-L4-Track4-DAY25-TruongDangMinhKhue-2A202603785-AV

Lấy số đo từ `src/av/results.json` và `src/av/results/*.csv` (`solution_sha` 8d69e379a10e). Mọi kết quả là mô phỏng trong AV-SIM. `python -m pytest -q`: 25/25 test PASS (cả 2 test bonus). `python verify.py --rerun`: mọi mục kết quả và rerun đều PASS.

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | "Mình đoán 3/3 bãi đỗ thành công: làm phồng 2 ô sẽ bịt kín ô đỗ rộng 3 ô nên plan_parking lùi về làm phồng 1 ô; cung bo bán kính 3 m cho độ cong khoảng 0.33 1/m < 0.40 nên check_path đạt, nhưng bán kính quay nhỏ nhất của xe là L/tan(0.55) = 4.57 m > 3 m nên lượt follow sẽ có max_cte khoảng 0.3-0.6 m ở góc cua, vẫn tới đích vì ở 1.5 m/s pure pursuit nhìn trước 1 m kịp sửa." | 2/3 bãi thành công. Hai bãi đạt có độ cong lớn nhất 0,391 và 0,383 1/m, `max_cte` khi bám 0,346 và 0,341 m. Bãi seed 15886113278255638629 không hợp lệ. | Sai một phần | `max_cte` nằm đúng khoảng đã đoán, nhưng số bãi thành công sai: bãi thứ nhất **không có** hành lang nào đạt độ hở mà `check_path` yêu cầu (xem mục 1). |
| A | "Mình đoán Stanley hỏng trước, ở 30 m/s với trễ 0.2 s (có thể cả 23 m/s ở 0.3 s), còn pure pursuit hoàn thành mọi ô. …" | Stanley hỏng trước: off_road ở 23 và 30 m/s từ τ = 0,2 s, ở 15 m/s từ τ = 0,3 s. Pure pursuit hoàn thành mọi tốc độ tới τ = 0,2 s, nhưng off_road ở τ = 0,3 s với **cả ba** tốc độ. | Đúng một phần | Đúng luật hỏng trước và đúng ô (30 m/s, 0,2 s). Sai ở hai chỗ: Stanley ở 23 m/s đã hỏng từ 0,2 s, và pure pursuit cũng hỏng ở 0,3 s. Lý do: biên ổn định của pure pursuit không phụ thuộc tốc độ (mục 2). |
| B | "Mình đoán ở trễ 0.1 s tune sẽ chọn k_lat nhỏ hoặc k_soft lớn (ví dụ k_lat 0.8-1.5, k_soft 2-4) …; trên seed eval ở trễ 0 và 0.1 s controller hoàn thành 4/4 với CTE rms khoảng 0.2-0.3 m, nhưng ở trễ 0.2 và 0.3 s sẽ hỏng (off_road) phần lớn seed …" | Chọn `k_lat = 2,5`, `k_soft = 1,0`. Eval: τ = 0 và 0,1 s hoàn thành 4/4, CTE rms trung vị 0,238 m. τ = 0,2 và 0,3 s hoàn thành 0/4 (off_road). | Đúng phần eval, sai phần tham số | Lưới chọn gain **lớn** nhất. Ở trễ 0,1 s vòng lặp còn ổn định, nên gain lớn chỉ làm giảm sai số lệch tĩnh trong khúc cua (mục 3), chưa gây dao động. |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở `δ_max = 0,55 rad`, trục cơ sở 2,8 m: R = L / tan δ = 2,8 / tan 0,55 = 2,8 / 0,6131 = **4,57 m**, tức độ cong 1/R = **0,219 1/m**.
- So với fillet 3 m (độ cong 0,333 1/m): cung 3 m chặt hơn mức xe quay được, nên xe không bám đúng cung đó mà cắt góc ra ngoài. Giới hạn 0,40 1/m của `check_path` rộng hơn khả năng thật của xe (0,219), vì nó đo trên dây cung dài 1 m. Vì vậy `plan_parking` của mình thử bán kính 1,5 × 3 = 4,5 m trước (gần 4,57 m). Nó chỉ lùi về 3 m, và về biên lệch ngang 0,3 m thay vì 0,6 m, khi đường dễ bám hơn không hợp lệ hoặc lượt `follow` thử bị va chạm. Ngoài ra nó mở một làn vào thẳng trước ô đỗ theo hướng đỗ, để giữ được làm phồng 2 ô ở phần còn lại của bãi.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích | `max_cte` khi bám (m) |
|---|---|---|---|---|---|
| 15886113278255638629 | Không (va chạm theo đĩa 0,45 m) | 0,653 | 35,0 | Không (va chạm ở 4,6 s) | 0,224 |
| 17712453201679706979 | Có | 0,391 | 35,8 | Có (23,9 s) | 0,346 |
| 5237624427886666022 | Có | 0,383 | 31,2 | Có (20,9 s) | 0,341 |

Nhận xét: với 2D path, `check_path` dùng `point_free(margin = 0,45)`. Hàm này yêu cầu cả khối 3 × 3 ô quanh mỗi điểm phải trống, tương đương làm phồng vật cản 1 ô theo hình vuông. Ở bãi 15886…, ba đảo 2 × 2 ô xếp chồng ở x ≈ 14–17 m cùng hai dãy ô đỗ chỉ để lại các khe ≤ 2 m. Mình chạy A* trên lưới làm phồng vuông 1 ô và **không tìm được đường** từ start tới goal. Vậy với định nghĩa của bộ kiểm, không có đường 2D nào hợp lệ cho bãi này, chứ không phải planner bỏ sót. Đây đúng là đánh đổi mà gợi ý TN C nêu: biên lớn thì an toàn nhưng có thể hết đường. Hai bãi còn lại có độ cong lớn nhất 0,38–0,39 1/m (≤ 0,40) ở những góc mà chân đường ngắn buộc `fillet` giảm bán kính, và xe vẫn tới đích với `max_cte` ≈ 0,34 m.

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m), đường trống, seed tuning đầu tiên (3154580001259182705). Biểu đồ: `src/av/figures/cte_vs_delay.png`.

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | ok / 0,0017 | ok / 0,0013 | ok / 0,0014 | **off_road** / 0,366 |
| pure pursuit | 23 | ok / 0,0047 | ok / 0,0018 | ok / 0,0025 | **off_road** / 0,479 |
| pure pursuit | 30 | ok / 0,0080 | ok / 0,0028 | ok / 0,0042 | **off_road** / 0,478 |
| Stanley | 15 | ok / 0,056 | ok / 0,056 | ok / 0,056 | **off_road** / 0,387 |
| Stanley | 23 | ok / 0,080 | ok / 0,080 | **off_road** / 0,326 | **off_road** / 0,325 |
| Stanley | 30 | ok / 0,095 | ok / 0,095 | **off_road** / 0,330 | **off_road** / 0,328 |

- **Luật hỏng trước:** Stanley, ở 23 m/s và 30 m/s với τ = 0,2 s (off_road, tiến độ 0,47 và 0,44). Ở cùng điều kiện, pure pursuit vẫn hoàn thành với CTE rms 0,0025 m và 0,0042 m. Pure pursuit chỉ hỏng ở τ = 0,3 s, khi đó hỏng ở cả 15, 23 và 30 m/s.
- **Cơ chế.** Quãng xe đi trong thời gian trễ: `v·τ` = 23 × 0,2 = **4,6 m**, và 30 × 0,2 = 6 m. Khoảng nhìn trước của pure pursuit `l_d = max(4, 0,5 v)` = 7,5 / 11,5 / 15 m ở 15 / 23 / 30 m/s. Stanley đo sai số tại **trục trước**, tức khoảng nhìn trước bằng 0. Tuyến tính hoá vòng hướng (mô hình tâm xe, `ψ' ≈ v δ / L`):
  - Stanley: `δ ≈ −e_ψ` cho `ψ'(t) = −(v/L) ψ(t − τ)`. Vòng có trễ này ổn định khi `(v/L)·τ < π/2`, tức `v·τ < (π/2)·L = 4,4 m`. Ta có 15 × 0,2 = 3,0 m (ổn định, ok), 23 × 0,2 = 4,6 m (vượt, off_road), 30 × 0,1 = 3,0 m (ok), 15 × 0,3 = 4,5 m (vượt, off_road). Tiêu chí này khớp **cả 12 ô** Stanley trong bảng.
  - Pure pursuit: `δ ≈ 2L·l_y / l_d²`, với `l_y ≈ −l_d e_ψ`, nên `ψ' ≈ −(2v / l_d) ψ`. Vì `l_d = 0,5 v` khi v ≥ 8 m/s, hằng số thời gian `l_d / (2v)` = **0,25 s ở mọi tốc độ**. Vì thế pure pursuit hỏng ở cùng một mức trễ (0,3 s) với cả ba tốc độ. Biên vòng hướng thuần là τ < (π/2)·0,25 = 0,39 s, nhưng vòng sai số ngang chồng lên làm biên thật nhỏ hơn, rơi vào khoảng 0,2–0,3 s.
  - Nói gọn: luật nào nhìn trước xa hơn quãng `v·τ` mà xe đi mù thì còn biên pha. Stanley không nhìn trước, nên chỉ chịu được trễ khi `v·τ` < 4,4 m.
- **Lệch tĩnh của Stanley.** CTE rms của Stanley không đổi giữa τ = 0 và 0,1 s (0,080 m ở 23 m/s), nên đó là sai số tĩnh chứ không phải dao động. Trong khúc cua, trục trước di chuyển theo hướng `yaw + δ`, nên số hạng sai số hướng của Stanley đã chứa sẵn δ ≈ Lκ. Cộng thêm feed-forward `atan(Lκ)` là tính độ cong hai lần. Để cân bằng, xe phải lệch ra ngoài cua một đoạn `e ≈ Lκ (v + k_soft) / k` = 2,8 × 0,00316 × 24 / 1,2 = **0,18 m** ở 23 m/s. Số đo `cte_max` là 0,187 m. Ở 30 m/s: tính được 0,23 m, đo được 0,214 m.
- **Độ êm:** so bằng `jerk_max_settled`, không bằng `jerk_max`. Lý do: khi có trễ, `n = τ/0,05` bước đầu xe chạy không lái (hàng đợi rỗng), rồi lệnh đầu tiên tới như một bước nhảy, nên `jerk_max` ≈ 36–40 m/s³ với mọi luật. Sau khi bỏ 1 s đầu, ở 23 m/s và τ = 0,1 s: pure pursuit 1,22 m/s³, Stanley 1,26 m/s³. Ở 30 m/s, cả hai luật cùng có ≈ 7,9 m/s³ ở τ = 0, đến từ vòng PI tốc độ khi giảm tốc vào cua (curve speed ≈ 26,4 m/s), không đến từ luật lái.

## 3. Controller cao tốc (TN B)

- Tham số chọn trên seed tuning ở trễ 0,1 s: `k_lat` = **2,5**, `k_soft` = **1,0**. Lý do (theo `tune.csv`): cả 9 ô đều hoàn thành 4/4, nên quyết định nằm ở CTE rms trung vị: 0,231 m (k_lat 2,5) < 0,235 (1,5) < 0,247–0,253 (0,8). Với cùng `k_lat`, `k_soft = 1` thấp hơn `k_soft = 4` khoảng 0,001 m. Điều này khớp với lệch tĩnh `e ≈ Lκ(v + k_soft)/k` ở mục 2: tăng `k` và giảm `k_soft` làm lệch tĩnh nhỏ đi. Chênh lệch giữa các ô chỉ khoảng 2–9 %, nên đây là chọn theo lệch tĩnh, không phải theo độ ổn định.
- Seed eval ở trễ 0 (trung vị 4 seed, `eval.quality.medians`):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | Có |
| CTE rms (m) | 0,238 | ≤ 0,30 | Có |
| `jerk_max_settled` (m/s³) | 6,10 | ≤ 8 | Có |
| Gia tốc ngang lớn nhất (m/s²) | 1,32 | ≤ 3,0 | Có |
| Thời gian hoàn thành (s) | 52,05 | | |
| Khoảng cách nhỏ nhất (m) | 1,50 | | |

Một seed eval (7430375758632231159) mất 68,65 s với CTE rms 0,44 m: xe phải bám sau xe cắt làn lâu hơn vì chưa có làn an toàn để đổi.

- **Ở trễ 0,1 s:** hoàn thành 4/4, CTE rms trung vị 0,238 m, `jerk_max_settled` 6,2 m/s³, gần như y hệt trễ 0. **Ở trễ 0,2 s:** 0/4, cả bốn off_road ở tiến độ 0,074–0,079 (khoảng 75–80 m đầu, trên đoạn thẳng), CTE rms trung vị 1,08 m. **Ở trễ 0,3 s:** 0/4, off_road ở tiến độ 0,055–0,058.
  - Vì sao: controller bám bằng Stanley tại trục trước, nên gặp đúng cơ chế ở mục 2. Ở khoảng 20–23 m/s, `v·τ` = 4,0–4,6 m, sát hoặc vượt ngưỡng (π/2)·L = 4,4 m của vòng hướng. Số hạng ngang `atan(k_lat e / (v + k_soft))` với `k_lat = 2,5` còn làm biên pha nhỏ thêm, nên xe mất ổn định ngay trên đoạn thẳng đầu tiên chứ không cần tới khúc cua.
  - Tham số tốt nhất ở 0,1 s **không** còn tốt ở 0,2 s. Lưới chỉ đổi gain ngang, trong khi giới hạn đến từ số hạng sai số hướng gain 1 và quãng đi mù `v·τ`. Muốn sống được ở 0,2 s phải thêm khoảng nhìn trước, bù trễ (dự đoán qua hàng đợi như MPC bù trễ ở mục 5) hoặc giới hạn lệnh lái (safety filter).

## 4. Giới hạn

1. **Chỉ là mô phỏng:** xe đạp động học 20 Hz, không có trượt lốp hay động lực học của actuator, và trễ được mô hình là một FIFO thuần `round(τ/0,05)` bước. Trễ thật thường kèm lọc thông thấp và nhiễu, nên ngưỡng `v·τ` ≈ 4,4 m chỉ đúng cho mô hình này, không suy ra cho xe thật.
2. **Một seed đường cho TN A:** không có xe khác thì đường giống nhau với mọi seed, nên mỗi ô trong bảng TN A là **một** lượt chạy duy nhất. Ngưỡng hỏng chỉ biết ở độ phân giải 0,1 s của lưới (chẳng hạn pure pursuit hỏng ở đâu đó giữa 0,2 và 0,3 s). TN B và TN C cũng chỉ có 4 seed eval và 3 bãi, nên trung vị có phương sai lớn (một seed eval có CTE rms 0,44 m so với khoảng 0,23 m ở ba seed còn lại).
3. **Phụ thuộc thiết kế và lưới:** controller chỉ chọn `k_lat × k_soft` trong lưới 3 × 3 bắt buộc, ở một tốc độ mặc định 23 m/s. Lệch tĩnh do feed-forward cộng hai lần trong Stanley làm CTE rms gồm cả phần lệch, nên thứ hạng tham số phản ánh lệch tĩnh nhiều hơn độ bền với trễ. Bãi đỗ thứ nhất thất bại vì định nghĩa độ hở của `check_path` cho path 2D (đĩa 0,45 m ≈ 3 × 3 ô), chưa thử path `(n, 3)` có hướng.

Thảo luận diffusion planner: planner học từ dữ liệu (Diffuser, Diffusion Policy) chỉ sinh **quỹ đạo**. Xe vẫn cần một controller bám quỹ đạo ở 20 Hz, nên kết luận TN A không đổi: luật bám không nhìn trước (Stanley) mất ổn định khi `v·τ` vượt khoảng (π/2)·L, bất kể quỹ đạo đến từ đâu. Thực tế còn tệ hơn, vì thời gian suy luận của mô hình diffusion (hàng chục đến hàng trăm ms) cộng thêm vào trễ của vòng kín nếu planner được gọi lại liên tục. Vì vậy cần bù trễ: dự đoán trạng thái qua hàng đợi như MPC bù trễ, hoặc chạy planner chậm phía trên một controller nhanh có khoảng nhìn trước.

## 5. Bonus

- **MPC** (`sweep-delay --mpc`, cùng đường, cùng seed):
  - Không bù trễ: hoàn thành ở τ = 0 và 0,1 s với CTE rms 0,013–0,017 m, tốt hơn Stanley (0,056–0,095 m) nhưng kém pure pursuit (0,0013–0,008 m). Ở τ = 0,2 s hỏng ở **cả 15 m/s**, trong khi Stanley và pure pursuit ở 15 m/s vẫn ok, vì MPC không bù trễ dùng gain cao, tối ưu cho mô hình không trễ.
  - Có bù trễ (`comp_delay = τ`): **hoàn thành cả 9 ô** τ ∈ {0,1; 0,2; 0,3} s × {15, 23, 30} m/s, CTE rms 0,016–0,030 m. Ví dụ ở 30 m/s và τ = 0,3 s: MPC bù trễ ok với CTE rms 0,030 m, `jerk_max_settled` 10,5 m/s³, còn pure pursuit và Stanley đều off_road.
  - Cái giá là độ êm: `jerk_max_settled` 9,4–12,0 m/s³ ở 23 m/s, so với 1,2–1,4 m/s³ của pure pursuit.
- **Safety filter** (`eval --safety`, cùng 4 seed eval, tham số đã chọn), xem `src/av/figures/eval_delay.png`:

| Trễ | Không filter: completed / CTE rms / `jerk_max_settled` | Có filter: completed / CTE rms / `jerk_max_settled` |
|---|---|---|
| 0 s | 4/4 / 0,238 / 6,1 | 4/4 / 0,238 / 6,4 |
| 0,1 s | 4/4 / 0,238 / 6,2 | 4/4 / 0,238 / 6,7 |
| 0,2 s | 0/4 / 1,075 / 505,5 | 4/4 / 0,350 / 81,0 |
| 0,3 s | 0/4 / 0,893 / 256,5 | 4/4 / 0,440 / 80,5 |

  - Filter kẹp `|δ| ≤ atan(a_lat_max L / v²)`, khoảng 0,016 rad ở 23 m/s. Kẹp này biến dao động phân kỳ thành một chu kỳ giới hạn bị chặn: gia tốc ngang lớn nhất ≈ 3,2–3,3 m/s², `filter_lat_steps` = 545–875 bước mỗi lượt. Xe về đích 8/8 lượt có trễ 0,2 và 0,3 s.
  - An toàn đổi lấy: CTE rms vượt ngưỡng 0,30 m (0,35 và 0,44), `jerk_max_settled` 40–130 m/s³ (xe lắc liên tục, không thoải mái). Ở trễ 0 có một seed (11177199406801086528) bị phanh TTC đúng 1 bước, làm `jerk_max_settled` từ 6,07 lên 96,6 m/s³. Phanh kiểu bước nhảy cũng có giá.
- **Trình bày:** `src/av/figures/plot.py` vẽ `cte_vs_delay.png` (CTE rms theo trễ, mỗi luật một đường, mỗi tốc độ một ô) và `eval_delay.png` từ `results/*.csv`.
- Mức thử thách: chưa chạy (cần mã eval của Key Coach).

## Nhận xét cá nhân

1. **Vì sao Stanley hỏng trước khi có trễ?** Stanley phản ứng theo sai số của xe ngay lúc này. Khi lệnh lái tới trễ, xe đã đi thêm một đoạn nên sai số đã thay đổi, mà Stanley vẫn sửa theo sai số cũ. Kết quả là xe sửa quá tay, lắc qua lắc lại rồi văng khỏi đường. Pure pursuit thì nhắm tới một điểm ở phía trước, nên lệnh tới trễ một chút xe vẫn đi gần đúng hướng. Nhưng nếu trễ quá lâu (0,3 s) thì pure pursuit cũng hỏng.
2. **Bãi đỗ không đỗ được có hợp lý không?** Hợp lý, vì khe quá hẹp nên xe không qua được. Bộ kiểm va chạm tự cộng thêm một khoảng đệm an toàn quanh xe (khoảng 1 ô, tức khoảng 0,45 m mỗi phía), nên các khe hẹp bị loại. Thà xe không đỗ được còn hơn đâm vào vật cản. Một hướng cải thiện: khi xe chạy chậm (như lúc đỗ, 1,5 m/s) thì có thể giảm khoảng đệm này để đi qua khe hẹp hơn, trừ khi khe thật sự hẹp hơn thân xe.
3. **Có muốn ngồi xe có safety filter ở trễ 0,2 s không?** Không. Filter giúp xe không đâm vào đâu, nhưng xe lắc mạnh thì người ngồi khó chịu, dễ say xe. Lắc nhiều cũng có nghĩa là bộ điều khiển chính đang không ổn định. Điều đó làm người dùng mất tin tưởng, và có thể không an toàn khi gặp tình huống khác. Mục tiêu hàng đầu là xe chạy êm, đến đích an toàn và chính xác. Filter chỉ nên là lớp bảo vệ cuối cùng, không thay được một bộ điều khiển tốt.

## Ghi nhận hỗ trợ

Phần "Nhận xét cá nhân" là câu trả lời của mình; AI chỉ sửa chính tả và diễn đạt. Ngoài ra, dùng trợ lý AI (Claude Code) để viết code các TODO 1–7 và 2 bonus, chạy thí nghiệm, vẽ biểu đồ và soạn nháp báo cáo này. Các dự đoán A/B/C cũng do AI viết và ghi bằng `run_lab.py predict` trước lượt chạy chính thức của từng thí nghiệm, nhưng sau khi đã chạy thử controller trên vài seed nháp (100–105, không phải seed tuning hay eval) để gỡ lỗi. Tài liệu: README, docstring trong repo, AV-SIM của anh Nguyễn Mậu Dũng.
