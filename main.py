import os


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    trans = b"0" * 46 + b"1" + b"0" * 22 + b"1" + b"0" * 13 + b"1" + b"0" * 172
    walls = b"#" * 128

    for fname in os.listdir(in_dir):
        if not fname.endswith(".in"):
            continue
        with open(os.path.join(in_dir, fname), "rb") as reader:
            data = reader.read()
        if not data.endswith(b"\n"):
            data += b"\n"
        nl = data.find(10)
        cursor = nl + 1
        answers = []

        for _ in range(int(data[:nl])):
            sp = data.find(32, cursor)
            nl = data.find(10, sp + 1)
            rows, cols = int(data[cursor:sp]), int(data[sp + 1 : nl])
            base, stride = nl + 1, cols + 1
            span = rows * stride
            limit = base + span
            cursor = limit

            s_abs, e_abs = data.find(83, base, limit), data.find(69, base, limit)
            s_rel, e_rel = s_abs - base, e_abs - base
            s_row, s_col = divmod(s_rel, stride)
            e_row, e_col = divmod(e_rel, stride)
            r_gap, c_gap = abs(e_row - s_row), abs(e_col - s_col)
            manh = r_gap + c_gap
            if manh == 1:
                answers.append("1")
                continue

            bend = base + s_row * stride + e_col
            h0, h1 = (s_abs + 1, bend + 1) if s_abs <= bend else (bend, s_abs)
            v0, v1 = (bend, e_abs) if bend <= e_abs else (e_abs, bend)
            if data.find(35, h0, h1) == -1 and 35 not in data[v0 + stride : v1 : stride]:
                answers.append(str(manh))
                continue

            if span >= 400 and data.count(35, base, limit) * 5 < span:
                r_step = stride if e_row >= s_row else -stride
                r_ptr = base + s_row * stride + min(s_col, e_col)
                box_w, flip, reach = c_gap + 1, s_col < e_col, 1
                for _ in range(r_gap + 1):
                    seg = data[r_ptr : r_ptr + box_w].translate(trans)
                    mask = int(seg[::-1] if flip else seg, 2)
                    reach &= mask
                    if not reach:
                        break
                    reach = (((mask + reach) ^ mask) | reach) & mask
                    r_ptr += r_step
                if (reach >> c_gap) & 1:
                    answers.append(str(manh))
                    continue

            ends, seals, walked, done = [s_rel, e_rel], [-1, -1], 0, None
            for idx in (0, 1):
                cur, goal, prev = ends[idx], ends[1 - idx], -1
                while cur != goal:
                    ptr = base + cur
                    if prev >= 0:
                        step = cur - prev
                        if 0 <= cur + step < span and data[ptr + step] == 46:
                            hz = step == 1 or step == -1
                            stop = (ptr + stride if step == 1 else max(base - 1, ptr - stride)) if hz else (limit if step > 0 else base - 1)
                            ray = data[ptr + step : stop : step]
                            k = len(ray) - len(ray.lstrip(b"."))
                            if (goal - cur) % step == 0 and 0 < (goal - cur) // step < k:
                                k = (goal - cur) // step
                            if k >= 2:
                                far, ws, perp = ptr + k * step, walls[:k], (stride if hz else 1)
                                b_lo = (cur < stride) if hz else (cur % stride == 0)
                                b_hi = (cur + stride >= span) if hz else (data[ptr + 1] == 10)
                                if (b_lo or data[ptr - perp : far - perp : step] == ws) and (b_hi or data[ptr + perp : far + perp : step] == ws):
                                    cur += k * step
                                    prev, walked = cur - step, walked + k
                                    if cur == goal:
                                        break
                                    ptr = base + cur
                    nbs = [v for v in (cur - 1, cur + 1, cur - stride, cur + stride) if v != prev and 0 <= v < span and data[base + v] >= 46]
                    if len(nbs) != 1:
                        if not nbs:
                            done = "-1"
                        break
                    prev, cur, walked = cur, nbs[0], walked + 1
                if done is not None or cur == goal:
                    if done is None:
                        done = str(walked)
                    break
                ends[idx], seals[idx] = cur, prev

            if done is not None:
                answers.append(done)
                continue

            s_cur, e_cur = ends
            raw, odd_c = data[base:limit], cols & 1
            if odd_c:
                raw = raw.replace(b"\n", b"\n\n")
            width = stride + odd_c
            if len(raw) & 1:
                raw += b"\n"

            top, half = (len(raw) >> 1) - 1, width >> 1
            half1 = half + 1
            bits = raw.translate(trans)
            free = [int(bits[0::2], 2), int(bits[1::2], 2)]
            s_idx = s_cur + (s_cur // stride) * odd_c
            e_idx = e_cur + (e_cur // stride) * odd_c
            fronts = [1 << (top - (s_idx >> 1)), 1 << (top - (e_idx >> 1))]
            par = [s_idx & 1, e_idx & 1]
            for cut in (s_cur, e_cur, seals[0], seals[1]):
                if cut >= 0:
                    m_idx = cut + (cut // stride) * odd_c
                    free[m_idx & 1] &= ~(1 << (top - (m_idx >> 1)))

            rem = 0
            for idx in (0, 1):
                if par[idx]:
                    rem += 1
                    mid = fronts[idx] | (fronts[idx] << half)
                    nbr = mid | (mid >> half1)
                    if not par[1 - idx] and (nbr & fronts[1 - idx]):
                        done = str(walked + rem)
                        break
                    fronts[idx] = nbr & free[0]
                    if not fronts[idx]:
                        done = "-1"
                        break
                    free[0] ^= fronts[idx]
                    par[idx] = 0
            if done is not None:
                answers.append(done)
                continue

            front_s, front_e = fronts
            even_free, odd_free = free
            min_rem = abs(e_cur // stride - s_cur // stride) + abs(e_cur % stride - s_cur % stride)
            while True:
                if front_s.bit_count() > front_e.bit_count():
                    front_s, front_e = front_e, front_s
                for step_hit in (2, 4, 6, 8):
                    mid = front_s | (front_s << half1)
                    odd1 = (mid | (mid >> half)) & odd_free
                    odd_free ^= odd1
                    mid = odd1 | (odd1 << half)
                    nbr = mid | (mid >> half1)
                    if rem + step_hit >= min_rem and (nbr & front_e):
                        done = str(walked + rem + step_hit)
                        break
                    front_s = nbr & even_free
                    even_free ^= front_s
                if done is not None or not front_s:
                    answers.append("-1" if done is None else done)
                    break
                rem += 8

        with open(os.path.join(out_dir, fname[:-3] + ".out"), "wb") as writer:
            writer.write(("\n".join(answers) + "\n").encode())


if __name__ == "__main__":
    main()
