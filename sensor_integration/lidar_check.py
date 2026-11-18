import sys, time, struct, serial
PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
BAUD, DUR, PKT = 230400, 5.0, 47

def table(p=0x4D):
    t = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ p) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        t.append(c)
    return t
T = table()
def crc8(d):
    c = 0
    for b in d: c = T[(c ^ b) & 0xFF]
    return c

ser = serial.Serial(PORT, BAUD, timeout=0.5)
ser.reset_input_buffer()
buf = bytearray(); good = bad = nbytes = 0; speeds = []; front = []; last = None
end = time.time() + DUR
print(f"Reading {PORT} @ {BAUD} for {DUR:.0f}s ...")
while time.time() < end:
    ch = ser.read(512); nbytes += len(ch); buf.extend(ch)
    while len(buf) >= PKT:
        i = buf.find(b"\x54\x2c")
        if i < 0: del buf[:-1]; break
        if i: del buf[:i]
        if len(buf) < PKT: break
        p = bytes(buf[:PKT])
        if crc8(p[:-1]) == p[-1]:
            good += 1
            spd, a0 = struct.unpack_from("<HH", p, 2); a0 /= 100
            pts = [struct.unpack_from("<HB", p, 6 + k*3) for k in range(12)]
            speeds.append(spd); last = (a0, pts)
            if a0 > 350 or a0 < 10: front += [d for d, _ in pts if d > 0]
            del buf[:PKT]
        else:
            bad += 1; del buf[:1]
ser.close()
print(f"\nBytes: {nbytes}  Valid packets: {good}  CRC fails: {bad}")
if nbytes == 0: print("NO DATA - is the LiDAR spinning? cable seated?"); sys.exit()
if good == 0: print("Bytes but no valid packets - baud/protocol mismatch"); sys.exit()
s = sum(speeds)/len(speeds)
print(f"Speed: {s:.0f} deg/s (~{s/360:.1f} Hz, expect ~10)")
print(f"Packets/s: {good/DUR:.0f} (expect ~400)")
if front: print(f"Front distance: ~{sorted(front)[len(front)//2]} mm")
print(f"Last packet @ {last[0]:.1f} deg, distances: {[d for d,_ in last[1]]}")
print("\nLiDAR OK -> next: ROS 2 driver" if bad < good*0.05 else "\nHigh CRC errors -> check cable/USB")
