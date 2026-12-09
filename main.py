import os


def main():
    trans = bytes.maketrans(b".SE#", b"1110")
    walls = b"#" * 132
    in_dir = os.getenv("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.getenv("MAKEFUN_OUTPUT_DIR", "/output")
    o_bin = getattr(os, "O_BINARY", 0)
    w_flags = os.O_WRONLY | os.O_CREAT | os.O_TRUNC | o_bin
    for name in os.listdir(in_dir):
        if not name.endswith(".in"):
            continue
        fd = os.open(f"{in_dir}/{name}", os.O_RDONLY | o_bin)
        data = os.read(fd, 1 << 20)
        os.close(fd)
        pos = data.find(10) + 1
        out = []
        for _ in range(int(data[: pos - 1])):
            sp = data.find(32, pos)
            nl = data.find(10, sp + 1)
            rows = int(data[pos:sp])
            cols = int(data[sp + 1 : nl])
            width = cols + 1
            pos = nl + 1 + rows * width
            raw = data[nl + 1 : pos]
            sparse = raw.count(35) * 5 < rows * cols
            raw = raw.replace(b"\n", b"#" if width & 1 else b"##")
            width |= 1
            start = raw.find(83)
            goal = raw.find(69)
            if abs(start - goal) in (1, width):
                out.append("1")
                continue
            grid = bytearray(raw + walls[: width + 1 - (len(raw) & 1)])
            steps = ans = 0
            for _ in (0, 1):
                while True:
                    nxt = -1
                    for d in (-1, 1, -width, width):
                        if grid[start + d] > 35:
                            nxt = -2 if nxt != -1 else start + d
                    if nxt < 0:
                        ans = -1 if nxt == -1 else 0
                        break
                    if nxt == goal:
                        ans = steps + 1
                        break
                    grid[start] = 35
                    step = nxt - start
                    if step in (-1, 1):
                        lim = grid.find(35, nxt) - 1 if step == 1 else grid.rfind(35, 0, start) + 1
                        if (start - goal) * (lim - goal) <= 0:
                            ans = steps + abs(goal - start)
                            break
                        lo = nxt if step == 1 else lim + 1
                        hi = lim if step == 1 else start
                        run = hi - lo
                        if run > 0:
                            w_seg = walls[:run]
                            if (lo < width or grid[lo - width : hi - width] == w_seg) and grid[lo + width : hi + width] == w_seg:
                                grid[lo:hi] = w_seg
                                steps += run + 1
                                start = lim
                                continue
                    start = nxt
                    steps += 1
                if ans:
                    break
                start, goal = goal, start
            if ans:
                out.append(str(ans))
                continue
            sr, sc = divmod(start, width)
            er, ec = divmod(goal, width)
            c_lo = ec if ec < sc else sc
            span = abs(ec - sc)
            min_steps = steps + abs(sr - er) + span
            c1 = sr * width + ec
            if 35 not in grid[sr * width + c_lo : sr * width + c_lo + span + 1] and 35 not in grid[min(c1, goal) : max(c1, goal) + 1 : width]:
                out.append(str(min_steps))
                continue
            if sparse:
                r_step = width if er >= sr else -width
                reach = 1
                for r_off in range(sr * width, er * width + r_step, r_step):
                    seg = grid[r_off + c_lo : r_off + c_lo + span + 1]
                    mask = int((seg[::-1] if ec > sc else seg).translate(trans), 2)
                    reach &= mask
                    if not reach:
                        break
                    reach = (((mask + reach) ^ mask) | reach) & mask
                if reach >> span:
                    out.append(str(min_steps))
                    continue
            grid[start] = grid[goal] = 35
            bits = grid.translate(trans)
            top = (len(bits) >> 1) - 1
            avail = [int(bits[0::2], 2), int(bits[1::2], 2)]
            par_s = start & 1
            par_e = goal & 1
            cur_s = 1 << (top - (start >> 1))
            cur_e = 1 << (top - (goal >> 1))
            hs = width >> 1
            hs1 = hs + 1
            ans = -1
            while True:
                steps += 1
                if not (steps & 3) and cur_s.bit_count() > cur_e.bit_count():
                    cur_s, cur_e, par_s, par_e = cur_e, cur_s, par_e, par_s
                if not par_s:
                    nb = cur_s | (cur_s << 1) | (cur_s >> hs) | (cur_s << hs1)
                else:
                    nb = cur_s | (cur_s >> 1) | (cur_s << hs) | (cur_s >> hs1)
                par_s ^= 1
                if steps >= min_steps and par_s == par_e and (nb & cur_e):
                    ans = steps
                    break
                cur_s = nb & avail[par_s]
                if not cur_s:
                    break
                avail[par_s] ^= cur_s
            out.append(str(ans))
        fd = os.open(f"{out_dir}/{name[:-3]}.out", w_flags, 0o644)
        os.write(fd, ("\n".join(out) + "\n").encode())
        os.close(fd)


main()
